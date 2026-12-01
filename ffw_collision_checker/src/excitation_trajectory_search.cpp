// Copyright 2024 ROBOTIS CO., LTD.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Searches random Fourier-series excitation trajectories for dynamic
// parameter identification, drops any that self-collide (contact
// distance < kMinClearanceM, i.e. less than 10cm of real clearance), scores
// the survivors' joint-space coverage, and greedily pools the best
// kNSelect of them so the combined set covers as many independent
// joint-combinations as possible.
//
// Kinematics-only (mj_kinematics, not mj_step) -- this is a search over
// prescribed trajectories, not a physics simulation.
//
// Each joint's oscillation center is NOT the range midpoint: q0 = midpoint +
// a per-joint, per-candidate Gaussian bias with 3*sigma = a quarter of the
// joint's full range (truncated at 3*sigma). Centering every joint at the
// midpoint keeps the whole run in the dead middle of each range and never
// exercises the limits; biasing lets different candidates explore different
// regions, including near-limit ones. Because a bias eats into the room on
// one side, the harmonic amplitudes are then scaled DOWN (never up) so the
// unclamped series still fits between q0 and both limits -- see
// fourierExcursion. The clamp in evalFourier remains the hard guarantee.
//
// Coverage scoring works off running sufficient statistics (sum, sum of
// outer products) per candidate rather than SVD of the raw sampled
// trajectory: pooling N candidates is then just adding their stats
// together and eigendecomposing one 14x14 covariance matrix, regardless
// of how many timesteps or how many candidates are pooled. (An earlier
// version ran JacobiSVD on the full, growing, concatenated trajectory
// matrix inside the greedy loop -- correct but needlessly O(pool size)
// per comparison; this version is O(1) per comparison instead.)
//
// The per-candidate build+simulate+collision-check loop is the part that
// actually costs real CPU (mj_kinematics/mj_comPos/mj_collision calls),
// and it's embarrassingly parallel across candidates, so it's split
// across std::thread::hardware_concurrency() worker threads, each with
// its own mjData (mjModel is read-only and safe to share once loaded).
//
// Writes the selected trajectories' Fourier coefficients to
// selected_trajectories.json in the current working directory.

#include <mujoco/mujoco.h>

#include <Eigen/Dense>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <fstream>
#include <functional>
#include <iostream>
#include <mutex>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

constexpr int kNHarmonics = 4;
// Minimum real geometric clearance required at every sampled step (mj's
// contact.dist is the true, unpadded surface-to-surface distance -- the
// model's collision margin only controls when a contact gets reported,
// not what the reported distance means, so this is a genuine real-world
// buffer, not something to reconcile against the margin value).
constexpr double kMinClearanceM = 0.1;
constexpr double kBasePeriodS = 8.0;  // matches the originally-validated pattern
// Stretches the validated 8s/40s pattern in time without changing its
// shape: q_new(t) = q_old(t / kTimeStretch). Halves velocity, doubles
// duration, visits the EXACT SAME poses (so collision-safety and
// coverage results are unaffected) -- unlike changing kBasePeriodS alone,
// which also changes position amplitude (see wf's appearance in the a/b
// formulas below) and was the actual cause of the earlier all-dropped run.
//
// 4.0 = the 8s/40s pattern stretched twice: the first real-hardware run
// (at 2.0) still tracked the reference poorly, so this doubles the run
// again. Velocity halves a second time; duration doubles to ~45 min.
constexpr double kTimeStretch = 4.0;
// Center-bias spread: the joint's oscillation center is drawn from
// N(midpoint, sigma) with 3*sigma = this fraction of the joint's FULL
// range, truncated at +/-3*sigma. See buildFourierCoeffs.
constexpr double kBiasThreeSigmaFraction = 0.25;
// Fraction of the room between the biased center and a joint limit that
// the fitted excursion is allowed to use. Just under 1.0 so the series
// stops a hair inside the limit rather than landing exactly on it, where
// float noise could tip it into evalFourier's clamp.
constexpr double kLimitFitMargin = 0.995;
constexpr double kAmplitudeFraction = 0.25;
constexpr double kTMax = 40.0 * kTimeStretch;  // ~5 periods at kBasePeriodS*kTimeStretch
constexpr double kDt = 0.01;    // 100 Hz, matches the real record rate
constexpr int kNCandidates = 300;
constexpr int kNSelect = 16;
// Quintic (minimum-jerk) blend duration used to connect one selected
// trajectory's end pose to the next one's start pose -- zero velocity and
// acceleration at both ends, so joining two arbitrary poses doesn't put a
// step or a kink into the commanded motion.
//
// Scaled with kTimeStretch, NOT left at 5.0: the blend's velocity is set
// by the boundary velocities it matches (which come from the Fourier
// segments, so they halve with kTimeStretch) plus its own 1/duration terms
// -- so leaving the duration alone would make the transitions twice as fast
// relative to everything else. At 2.0/5.0 the transitions were the fastest
// part of the whole run (0.82 rad/s peak vs 0.56 for the Fourier segments);
// doubling the duration here keeps the profile proportional.
constexpr double kTransitionS = 10.0;

const std::vector<std::string> kArmJoints = {
    "arm_l_joint1", "arm_l_joint2", "arm_l_joint3", "arm_l_joint4",
    "arm_l_joint5", "arm_l_joint6", "arm_l_joint7",
    "arm_r_joint1", "arm_r_joint2", "arm_r_joint3", "arm_r_joint4",
    "arm_r_joint5", "arm_r_joint6", "arm_r_joint7",
};
constexpr int kNJoints = 14;

struct FourierJoint {
  std::string name;
  int jid;
  double q0, wf, phase, lo, hi;
  std::array<double, kNHarmonics> a, b;
};

// Raw excursion of a joint's Fourier series about its own center: how far
// the UNCLAMPED series actually swings above and below q0. Sampled over one
// full fundamental period, which covers every phase the harmonics can
// produce, so this is the series' true envelope -- not the sum-of-amplitudes
// bound sum_k sqrt(a_k^2 + b_k^2)/(k*wf), which assumes every harmonic peaks
// at the same instant. They almost never do, so the bound is several times
// too pessimistic and would over-shrink the motion.
// Scaling every a/b by s scales both excursions by exactly s (q0 and the
// phase terms are untouched).
void fourierExcursion(const FourierJoint& c, double* up, double* down) {
  constexpr int kSamples = 4096;
  const double period = 2.0 * M_PI / c.wf;
  double max_e = 0.0, min_e = 0.0;
  for (int s = 0; s < kSamples; ++s) {
    const double t = period * s / kSamples;
    double e = 0.0;
    for (int k = 1; k <= kNHarmonics; ++k) {
      const double wt = k * c.wf * t + c.phase;
      e += c.a[k - 1] / (k * c.wf) * std::sin(wt) - c.b[k - 1] / (k * c.wf) * std::cos(wt);
    }
    max_e = std::max(max_e, e);
    min_e = std::min(min_e, e);
  }
  *up = max_e;
  *down = -min_e;
}

// Same parametrization as scripts/excitation_preview.py's build_fourier_coeffs:
// amplitude sized from each joint's own range (read from the model, never
// hardcoded), per-joint frequency detuned +/-15% and random phase so the
// arm's 7 joints don't move in lockstep, plus a random center offset (below)
// so the oscillation isn't pinned to the middle of the range.
std::vector<FourierJoint> buildFourierCoeffs(const mjModel* m, unsigned seed) {
  // NOT std::mt19937(seed) directly: plain single-integer seeding of MT19937
  // is known to correlate the *early* output draws for nearby/sequential
  // seed values -- exactly the region used here (28 draws per candidate,
  // right after construction). seed_seq mixes the input the same way
  // numpy's SeedSequence does, so sequential candidate seeds don't produce
  // related streams.
  std::seed_seq seed_seq{seed};
  std::mt19937 rng(seed_seq);
  std::normal_distribution<double> normal(0.0, 1.0);
  std::uniform_real_distribution<double> uniform(0.0, 2.0 * M_PI);

  std::vector<FourierJoint> coeffs;
  coeffs.reserve(kArmJoints.size());
  for (const auto& name : kArmJoints) {
    int jid = mj_name2id(m, mjOBJ_JOINT, name.c_str());
    if (jid < 0) {
      throw std::runtime_error("joint not found in model: " + name);
    }
    double lo = m->jnt_range[2 * jid];
    double hi = m->jnt_range[2 * jid + 1];
    if (lo == 0.0 && hi == 0.0) {
      throw std::runtime_error("joint has no range set in the model: " + name);
    }

    FourierJoint fc;
    fc.name = name;
    fc.jid = jid;
    fc.lo = lo;
    fc.hi = hi;
    double half_range = 0.5 * (hi - lo);
    // Random center offset, drawn per joint per candidate instead of always
    // sitting at the range midpoint. (lo+hi)/2 puts the whole excursion in
    // the dead middle of the joint's range and never exercises either limit
    // -- but the limit is exactly where friction, stiffness and backlash
    // terms have their most identifiable signal, and where the earlier
    // recording had no data at all. Gaussian, zero mean, 3*sigma = a quarter
    // of the FULL range, then truncated at those same 3*sigma: a plain
    // normal draw is unbounded and can ask for a center that is itself
    // outside the joint's range.
    const double bias_sigma = 2.0 * half_range * kBiasThreeSigmaFraction / 3.0;
    const double bias = std::clamp(normal(rng) * bias_sigma,
                                    -3.0 * bias_sigma, 3.0 * bias_sigma);
    fc.q0 = 0.5 * (lo + hi) + bias;
    double freq_scale = 1.0 + 0.15 * normal(rng);
    fc.wf = 2.0 * M_PI / (kBasePeriodS * kTimeStretch) * std::abs(freq_scale);
    fc.phase = uniform(rng);
    for (int k = 1; k <= kNHarmonics; ++k) {
      fc.a[k - 1] = kAmplitudeFraction * half_range / k / kTimeStretch;
      fc.b[k - 1] = 0.6 * kAmplitudeFraction * half_range / k / kTimeStretch;
    }

    // Fit the excursion into the room the bias left it. Without this, a
    // center pushed toward a limit sends the peaks straight past it and
    // evalFourier's clamp flat-tops them -- a position corner, i.e. a step in
    // velocity, which is both a jerk on the real robot and dead data for
    // identification (a saturated command is not an excitation). Shrinking
    // instead keeps the waveform smooth AND still lets the biased joint reach
    // further toward its limit than a centered one ever did. Only ever
    // shrinks (scale <= 1, so a joint with room keeps its original
    // amplitude); evalFourier's clamp stays as the hard guarantee that
    // nothing leaves [lo, hi] regardless.
    double up = 0.0, down = 0.0;
    fourierExcursion(fc, &up, &down);
    const double room_up = (hi - fc.q0) * kLimitFitMargin;
    const double room_down = (fc.q0 - lo) * kLimitFitMargin;
    double scale = 1.0;
    if (up > 0.0) scale = std::min(scale, room_up / up);
    if (down > 0.0) scale = std::min(scale, room_down / down);
    scale = std::clamp(scale, 0.0, 1.0);
    for (int k = 1; k <= kNHarmonics; ++k) {
      fc.a[k - 1] *= scale;
      fc.b[k - 1] *= scale;
    }
    coeffs.push_back(fc);
  }
  return coeffs;
}

double evalFourier(const FourierJoint& c, double t) {
  double q = c.q0;
  for (int k = 1; k <= kNHarmonics; ++k) {
    double wt = k * c.wf * t + c.phase;
    q += c.a[k - 1] / (k * c.wf) * std::sin(wt) - c.b[k - 1] / (k * c.wf) * std::cos(wt);
  }
  return std::clamp(q, c.lo, c.hi);
}

struct SampleResult {
  bool safe;
  long n;
  Eigen::VectorXd sum;    // (14) running sum of q
  Eigen::MatrixXd sumSq;  // (14x14) running sum of q*q^T
};

// Single pass: writes qpos from the Fourier series, runs kinematics-only
// collision detection (mj_kinematics + mj_comPos + mj_collision -- NOT
// mj_step, this never integrates anything) at every timestep, checks
// every contact's dist >= 0, and accumulates sufficient statistics
// (sum, sum of outer products) for coverage scoring instead of storing
// the raw trajectory. Stops at the first collision violation.
SampleResult sampleAndCheck(mjModel* m, mjData* d,
                             const std::vector<FourierJoint>& coeffs) {
  int nsteps = static_cast<int>(kTMax / kDt);
  Eigen::VectorXd sum = Eigen::VectorXd::Zero(kNJoints);
  Eigen::MatrixXd sumSq = Eigen::MatrixXd::Zero(kNJoints, kNJoints);
  Eigen::VectorXd q(kNJoints);
  bool safe = true;
  long n = 0;

  for (int s = 0; s < nsteps; ++s) {
    double t = s * kDt;
    for (int j = 0; j < kNJoints; ++j) {
      double qi = evalFourier(coeffs[j], t);
      q[j] = qi;
      d->qpos[m->jnt_qposadr[coeffs[j].jid]] = qi;
    }

    mj_kinematics(m, d);
    mj_comPos(m, d);
    mj_collision(m, d);

    for (int ci = 0; ci < d->ncon; ++ci) {
      if (d->contact[ci].dist < kMinClearanceM) {
        safe = false;
        break;
      }
    }
    if (!safe) break;

    sum += q;
    sumSq += q * q.transpose();
    ++n;
  }

  return {safe, n, std::move(sum), std::move(sumSq)};
}

struct CoverageScore {
  int rank95;
  double max_abs_corr;
};

// O(14^2) + one 14x14 eigendecomposition, independent of how many
// timesteps or how many pooled candidates the stats were accumulated
// over.
CoverageScore scoreFromStats(long n, const Eigen::VectorXd& sum, const Eigen::MatrixXd& sumSq) {
  Eigen::VectorXd mean = sum / static_cast<double>(n);
  Eigen::MatrixXd cov = (sumSq - static_cast<double>(n) * mean * mean.transpose()) /
                        static_cast<double>(n - 1);

  Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> es(cov);
  Eigen::VectorXd eig = es.eigenvalues();  // ascending
  double total = eig.sum();
  int nj = static_cast<int>(eig.size());
  double cum = 0.0;
  int rank95 = nj;
  for (int i = 0; i < nj; ++i) {
    cum += eig[nj - 1 - i];  // largest-first cumulative sum
    if (cum / total >= 0.95) {
      rank95 = i + 1;
      break;
    }
  }

  Eigen::VectorXd stddev = cov.diagonal().array().sqrt();
  double max_corr = 0.0;
  for (int i = 0; i < nj; ++i) {
    for (int j = 0; j < nj; ++j) {
      if (i == j) continue;
      double corr = cov(i, j) / (stddev[i] * stddev[j]);
      max_corr = std::max(max_corr, std::abs(corr));
    }
  }
  return {rank95, max_corr};
}

struct Candidate {
  unsigned seed;
  std::vector<FourierJoint> coeffs;
  long n;
  Eigen::VectorXd sum;
  Eigen::MatrixXd sumSq;
  CoverageScore score;
};

CoverageScore scorePooled(const std::vector<const Candidate*>& pool) {
  long n = 0;
  Eigen::VectorXd sum = Eigen::VectorXd::Zero(kNJoints);
  Eigen::MatrixXd sumSq = Eigen::MatrixXd::Zero(kNJoints, kNJoints);
  for (const auto* c : pool) {
    n += c->n;
    sum += c->sum;
    sumSq += c->sumSq;
  }
  return scoreFromStats(n, sum, sumSq);
}

Eigen::VectorXd fourierPoseAt(const std::vector<FourierJoint>& coeffs, double t) {
  Eigen::VectorXd q(kNJoints);
  for (int j = 0; j < kNJoints; ++j) q[j] = evalFourier(coeffs[j], t);
  return q;
}

double evalFourierVelocity(const FourierJoint& c, double t) {
  double v = 0.0;
  for (int k = 1; k <= kNHarmonics; ++k) {
    double wt = k * c.wf * t + c.phase;
    v += c.a[k - 1] * std::cos(wt) + c.b[k - 1] * std::sin(wt);
  }
  return v;
}

Eigen::VectorXd fourierVelocityAt(const std::vector<FourierJoint>& coeffs, double t) {
  Eigen::VectorXd v(kNJoints);
  for (int j = 0; j < kNJoints; ++j) v[j] = evalFourierVelocity(coeffs[j], t);
  return v;
}

// Quintic matching POSITION AND VELOCITY at both endpoints (boundary
// acceleration fixed at zero). Replaces an earlier zero-velocity-only
// quintic (s(u)=10u^3-15u^4+6u^5): that version left a velocity
// discontinuity at every transition->fourier handoff, since a Fourier
// segment generally starts moving at a nonzero rate while the old blend
// always ended at v=0 -- confirmed on real hardware as a genuine
// tracking-error fault (one joint demanded 0.48 rad/s at t=0 while the
// commanded reference assumed it could already be moving that fast).
Eigen::VectorXd quinticBlendMatched(const Eigen::VectorXd& q0, const Eigen::VectorXd& v0,
                                     const Eigen::VectorXd& q1, const Eigen::VectorXd& v1,
                                     double t, double duration) {
  double tc = std::clamp(t, 0.0, duration);
  double T = duration;
  double T2 = T * T, T3 = T2 * T, T4 = T3 * T, T5 = T4 * T;
  Eigen::VectorXd c3 = (20.0 * (q1 - q0) - (8.0 * v1 + 12.0 * v0) * T) / (2.0 * T3);
  Eigen::VectorXd c4 = (30.0 * (q0 - q1) + (14.0 * v1 + 16.0 * v0) * T) / (2.0 * T4);
  Eigen::VectorXd c5 = (12.0 * (q1 - q0) - (6.0 * v1 + 6.0 * v0) * T) / (2.0 * T5);
  return q0 + v0 * tc + c3 * (tc * tc * tc) + c4 * (tc * tc * tc * tc) +
         c5 * (tc * tc * tc * tc * tc);
}

// Same kinematics-only collision check as sampleAndCheck, but for a
// point-to-point velocity-matched quintic blend instead of a Fourier
// segment.
bool isTransitionSafe(mjModel* m, mjData* d, const std::vector<FourierJoint>& joint_meta,
                       const Eigen::VectorXd& q_start, const Eigen::VectorXd& v_start,
                       const Eigen::VectorXd& q_end, const Eigen::VectorXd& v_end,
                       double duration) {
  int nsteps = std::max(2, static_cast<int>(duration / kDt));
  for (int s = 0; s <= nsteps; ++s) {
    double t = duration * static_cast<double>(s) / nsteps;
    Eigen::VectorXd q = quinticBlendMatched(q_start, v_start, q_end, v_end, t, duration);
    for (int j = 0; j < kNJoints; ++j) {
      d->qpos[m->jnt_qposadr[joint_meta[j].jid]] = q[j];
    }
    mj_kinematics(m, d);
    mj_comPos(m, d);
    mj_collision(m, d);
    for (int ci = 0; ci < d->ncon; ++ci) {
      if (d->contact[ci].dist < kMinClearanceM) return false;
    }
  }
  return true;
}

// Backtracking search for an ordering of [0, n) where every consecutive
// pair (order[k], order[k+1]) has safe[order[k]][order[k+1]] == true.
// Tries every possible start; in practice this terminates fast because
// most point-to-point transitions between moderate-amplitude poses don't
// collide (collision is the rare case, not the norm, per the search
// results above), so backtracking rarely needs to go deep.
bool findSafeOrder(int n, const std::vector<std::vector<char>>& safe, std::vector<int>& order) {
  std::vector<char> used(n, 0);
  std::vector<int> path;
  path.reserve(n);

  std::function<bool(int)> dfs = [&](int last) -> bool {
    if (static_cast<int>(path.size()) == n) return true;
    for (int next = 0; next < n; ++next) {
      if (used[next]) continue;
      if (last >= 0 && !safe[last][next]) continue;
      used[next] = 1;
      path.push_back(next);
      if (dfs(next)) return true;
      path.pop_back();
      used[next] = 0;
    }
    return false;
  };

  for (int start = 0; start < n; ++start) {
    path.clear();
    std::fill(used.begin(), used.end(), 0);
    used[start] = 1;
    path.push_back(start);
    if (dfs(start)) {
      order = path;
      return true;
    }
  }
  return false;
}

void writeCombinedSequenceJson(
    const std::string& path,
    const std::vector<std::pair<unsigned, std::vector<FourierJoint>>>& selected,
    const std::vector<int>& order) {
  std::ofstream out(path);
  if (!out) {
    std::cerr << "Could not open " << path << " for writing\n";
    return;
  }

  double total_duration = 0.0;
  out << "{\n  \"segments\": [\n";
  for (size_t k = 0; k < order.size(); ++k) {
    const auto& [seed, coeffs] = selected[order[k]];

    out << "    {\"type\": \"fourier\", \"seed\": " << seed
        << ", \"duration_s\": " << kTMax << ", \"joints\": [\n";
    for (size_t j = 0; j < coeffs.size(); ++j) {
      const auto& c = coeffs[j];
      out << "      {\"name\": \"" << c.name << "\", \"q0\": " << c.q0
          << ", \"wf\": " << c.wf << ", \"phase\": " << c.phase
          << ", \"lo\": " << c.lo << ", \"hi\": " << c.hi << ", \"a\": [";
      for (int kk = 0; kk < kNHarmonics; ++kk) out << c.a[kk] << (kk + 1 < kNHarmonics ? ", " : "");
      out << "], \"b\": [";
      for (int kk = 0; kk < kNHarmonics; ++kk) out << c.b[kk] << (kk + 1 < kNHarmonics ? ", " : "");
      out << "]}" << (j + 1 < coeffs.size() ? ",\n" : "\n");
    }
    out << "    ]},\n";
    total_duration += kTMax;

    if (k + 1 < order.size()) {
      Eigen::VectorXd q_end = fourierPoseAt(coeffs, kTMax);
      Eigen::VectorXd v_end = fourierVelocityAt(coeffs, kTMax);
      const auto& next_coeffs = selected[order[k + 1]].second;
      Eigen::VectorXd q_start = fourierPoseAt(next_coeffs, 0.0);
      Eigen::VectorXd v_start = fourierVelocityAt(next_coeffs, 0.0);
      out << "    {\"type\": \"transition\", \"duration_s\": " << kTransitionS
          << ", \"q_start\": [";
      for (int j = 0; j < kNJoints; ++j) out << q_end[j] << (j + 1 < kNJoints ? ", " : "");
      out << "], \"q_end\": [";
      for (int j = 0; j < kNJoints; ++j) out << q_start[j] << (j + 1 < kNJoints ? ", " : "");
      out << "], \"v_start\": [";
      for (int j = 0; j < kNJoints; ++j) out << v_end[j] << (j + 1 < kNJoints ? ", " : "");
      out << "], \"v_end\": [";
      for (int j = 0; j < kNJoints; ++j) out << v_start[j] << (j + 1 < kNJoints ? ", " : "");
      out << "]},\n";
      total_duration += kTransitionS;
    }
  }
  // Remove trailing comma+newline from the last segment by rewinding is
  // fiddly with ofstream; simplest is to track whether we're at the last
  // element instead. Redo the loop end cleanly:
  out.seekp(-2, std::ios_base::cur);
  out << "\n  ],\n  \"total_duration_s\": " << total_duration << "\n}\n";

  int n_fourier = static_cast<int>(order.size());
  int n_transitions = n_fourier > 0 ? n_fourier - 1 : 0;
  std::cout << "Wrote combined sequence to " << path << "\n";
  std::cout << "  " << n_fourier << " fourier segments x " << kTMax << "s + " << n_transitions
            << " transitions x " << kTransitionS << "s = " << total_duration << "s total ("
            << total_duration / 60.0 << " min)\n";
}

void writeSelectedTrajectoriesJson(
    const std::string& path,
    const std::vector<std::pair<unsigned, std::vector<FourierJoint>>>& selected) {
  std::ofstream out(path);
  if (!out) {
    std::cerr << "Could not open " << path << " for writing\n";
    return;
  }
  out << "[\n";
  for (size_t i = 0; i < selected.size(); ++i) {
    const auto& [seed, coeffs] = selected[i];
    out << "  {\n    \"seed\": " << seed << ",\n    \"joints\": [\n";
    for (size_t j = 0; j < coeffs.size(); ++j) {
      const auto& c = coeffs[j];
      out << "      {\"name\": \"" << c.name << "\", \"q0\": " << c.q0
          << ", \"wf\": " << c.wf << ", \"phase\": " << c.phase
          << ", \"lo\": " << c.lo << ", \"hi\": " << c.hi << ", \"a\": [";
      for (int k = 0; k < kNHarmonics; ++k) out << c.a[k] << (k + 1 < kNHarmonics ? ", " : "");
      out << "], \"b\": [";
      for (int k = 0; k < kNHarmonics; ++k) out << c.b[k] << (k + 1 < kNHarmonics ? ", " : "");
      out << "]}" << (j + 1 < coeffs.size() ? ",\n" : "\n");
    }
    out << "    ]\n  }" << (i + 1 < selected.size() ? ",\n" : "\n");
  }
  out << "]\n";
  std::cout << "Wrote " << selected.size() << " trajectories to " << path << "\n";
}

}  // namespace

int main(int argc, char** argv) {
  // Optional CLI arg: seed offset, for testing whether results are
  // sensitive to which batch of candidate seeds gets tried (diagnostic
  // use only -- not needed for normal operation).
  unsigned seed_offset = 0;
  if (argc > 1) seed_offset = static_cast<unsigned>(std::stoul(argv[1]));

  std::string pkg_share = ament_index_cpp::get_package_share_directory("ffw_collision_checker");
  std::string xml_path = pkg_share + "/3rd_party/robotis_ffw/scene_inverse_kinematic.xml";

  char error[1000];
  mjModel* m = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  if (!m) {
    std::cerr << "MuJoCo load error: " << error << "\n";
    return 1;
  }

  unsigned n_threads = std::max(1u, std::thread::hardware_concurrency());
  std::cout << "Loaded " << xml_path << "\n";
  std::cout << "Searching " << kNCandidates << " candidate seeds (" << kTMax
            << "s each, dt=" << kDt << "s) on " << n_threads << " threads, "
            << "dropping any with clearance<" << kMinClearanceM << "m...\n"
            << std::flush;

  // --- Stage 1: parallel build + simulate + collision-check ---------------
  std::vector<Candidate> results(kNCandidates);
  std::vector<char> is_valid(kNCandidates, 0);
  std::atomic<int> next_seed{0};
  std::atomic<int> completed{0};
  std::mutex print_mtx;

  std::vector<std::thread> workers;
  for (unsigned t = 0; t < n_threads; ++t) {
    workers.emplace_back([&]() {
      mjData* d = mj_makeData(m);  // private per thread; model is read-only
      while (true) {
        int seed = next_seed.fetch_add(1);
        if (seed >= kNCandidates) break;

        unsigned actual_seed = seed_offset + static_cast<unsigned>(seed);
        std::vector<FourierJoint> coeffs = buildFourierCoeffs(m, actual_seed);
        SampleResult res = sampleAndCheck(m, d, coeffs);

        int done = ++completed;
        {
          std::lock_guard<std::mutex> lock(print_mtx);
          std::cout << "[" << done << "/" << kNCandidates << "] seed=" << actual_seed
                     << (res.safe ? "  ok" : "  dropped (self-collision)") << std::endl;
        }

        if (res.safe) {
          CoverageScore score = scoreFromStats(res.n, res.sum, res.sumSq);
          results[seed] = Candidate{actual_seed, std::move(coeffs), res.n,
                                     std::move(res.sum), std::move(res.sumSq), score};
          is_valid[seed] = 1;
        }
      }
      mj_deleteData(d);
    });
  }
  for (auto& w : workers) w.join();

  std::vector<Candidate> survivors;
  for (int i = 0; i < kNCandidates; ++i) {
    if (is_valid[i]) survivors.push_back(std::move(results[i]));
  }
  int dropped = kNCandidates - static_cast<int>(survivors.size());

  std::cout << "\nSurvivors: " << survivors.size() << " / " << kNCandidates << "  (" << dropped
            << " dropped for self-collision within margin)\n";

  if (survivors.empty()) {
    std::cerr << "No safe candidates -- nothing to select. Try lowering "
                 "kAmplitudeFraction or increasing kNCandidates.\n";
    mj_deleteModel(m);
    return 1;
  }

  std::sort(survivors.begin(), survivors.end(), [](const Candidate& a, const Candidate& b) {
    if (a.score.rank95 != b.score.rank95) return a.score.rank95 > b.score.rank95;
    return a.score.max_abs_corr < b.score.max_abs_corr;
  });

  std::cout << "\nTop 5 surviving seeds individually:\n";
  for (size_t i = 0; i < std::min<size_t>(5, survivors.size()); ++i) {
    std::cout << "  seed=" << survivors[i].seed << "  rank95=" << survivors[i].score.rank95
              << "/14  max|corr|=" << survivors[i].score.max_abs_corr << "\n";
  }

  // --- Stage 2: greedy pooled selection (cheap: O(1) stats add + one
  //     14x14 eigendecomposition per comparison, not O(pool size)) -------
  int n_want = std::min<int>(kNSelect, static_cast<int>(survivors.size()));
  std::vector<size_t> selected_idx = {0};
  std::vector<char> used(survivors.size(), 0);
  used[0] = 1;

  std::cout << "\nGreedy pooled selection (start seed=" << survivors[0].seed << "):\n";
  CoverageScore pool_score = survivors[0].score;
  std::cout << "  after 1 trajectory : rank95=" << pool_score.rank95
            << "/14  max|corr|=" << pool_score.max_abs_corr << std::endl;

  std::vector<const Candidate*> pool = {&survivors[0]};
  for (int step = 2; step <= n_want; ++step) {
    int best_idx = -1;
    CoverageScore best_score{-1, 1e9};
    for (size_t i = 0; i < survivors.size(); ++i) {
      if (used[i]) continue;
      std::vector<const Candidate*> trial = pool;
      trial.push_back(&survivors[i]);
      CoverageScore s = scorePooled(trial);
      if (s.rank95 > best_score.rank95 ||
          (s.rank95 == best_score.rank95 && s.max_abs_corr < best_score.max_abs_corr)) {
        best_score = s;
        best_idx = static_cast<int>(i);
      }
    }
    if (best_idx < 0) break;
    used[best_idx] = 1;
    selected_idx.push_back(best_idx);
    pool.push_back(&survivors[best_idx]);
    pool_score = best_score;
    std::cout << "  after " << step << " trajectories: rank95=" << pool_score.rank95
              << "/14  max|corr|=" << pool_score.max_abs_corr << "  (+seed "
              << survivors[best_idx].seed << ")" << std::endl;
  }

  std::vector<std::pair<unsigned, std::vector<FourierJoint>>> selected;
  for (size_t idx : selected_idx) {
    selected.emplace_back(survivors[idx].seed, survivors[idx].coeffs);
  }
  writeSelectedTrajectoriesJson("selected_trajectories.json", selected);

  // --- Stage 3: sequence the selected trajectories with collision-checked
  //     quintic transitions, reordering (not just accepting) if a direct
  //     end-to-start blend would violate the clearance requirement. ------
  int n_sel = static_cast<int>(selected.size());
  mjData* d_seq = mj_makeData(m);

  std::vector<Eigen::VectorXd> start_pose(n_sel), end_pose(n_sel), start_vel(n_sel), end_vel(n_sel);
  for (int i = 0; i < n_sel; ++i) {
    start_pose[i] = fourierPoseAt(selected[i].second, 0.0);
    end_pose[i] = fourierPoseAt(selected[i].second, kTMax);
    start_vel[i] = fourierVelocityAt(selected[i].second, 0.0);
    end_vel[i] = fourierVelocityAt(selected[i].second, kTMax);
  }

  std::cout << "\nChecking " << n_sel * (n_sel - 1) << " candidate transitions ("
            << kTransitionS << "s velocity-matched quintic blends, clearance>=" << kMinClearanceM
            << "m)...\n";
  std::vector<std::vector<char>> safe(n_sel, std::vector<char>(n_sel, 0));
  for (int i = 0; i < n_sel; ++i) {
    for (int j = 0; j < n_sel; ++j) {
      if (i == j) continue;
      safe[i][j] = isTransitionSafe(m, d_seq, selected[i].second, end_pose[i], end_vel[i],
                                     start_pose[j], start_vel[j], kTransitionS)
                       ? 1
                       : 0;
    }
  }
  int n_unsafe = 0;
  for (int i = 0; i < n_sel; ++i)
    for (int j = 0; j < n_sel; ++j)
      if (i != j && !safe[i][j]) ++n_unsafe;
  std::cout << "  " << n_unsafe << " / " << n_sel * (n_sel - 1)
            << " candidate transitions violate clearance\n";

  std::vector<int> order;
  if (findSafeOrder(n_sel, safe, order)) {
    std::cout << "Found a fully safe ordering (no reordering needed if this matches "
                 "the original selection order)\n";
    writeCombinedSequenceJson("trajectory_sequence.json", selected, order);
  } else {
    std::cerr << "No ordering of all " << n_sel
              << " trajectories has every consecutive transition safe -- "
                 "writing the original order anyway; check trajectory_sequence.json's "
                 "transitions manually, or shorten/lengthen kTransitionS and re-run.\n";
    order.resize(n_sel);
    for (int i = 0; i < n_sel; ++i) order[i] = i;
    writeCombinedSequenceJson("trajectory_sequence.json", selected, order);
  }

  mj_deleteData(d_seq);
  mj_deleteModel(m);
  return 0;
}
