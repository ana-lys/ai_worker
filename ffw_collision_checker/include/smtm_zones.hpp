// Keep-out zones (boxes) placed relative to the live female row, for the arms / grippers / the held male.
//
// World-axis aligned boxes. Each face = anchor + offset (m) + frac * the row's span along that face's axis:
//   anchors  fem_min_x fem_max_x fem_min_y fem_max_y fem_min_z fem_max_z  (world AABB of all placed female
//            base + latch geoms), near_min_x .. near_max_z (AABB of the female closest to the right gripper site,
//            switching only when another one is 1 cm closer) and ground (0)
// Default (2026-12-15, operator): "under_row" — top 3 cm below the female closest to the gripper, front 3 cm in front
// (-x) of it, back at the row's +x edge, y over the whole row + 25 % of its length (centered), down to the ground.
// (2026-12-14 first version: 10 cm below the lowest / in front of the front-most female.)
// Box 2 "under_female" (2026-12-15): same y as box 1, x over the closest female, from box 1's top up to 10 mm under that female's bottom (with the 10 mm IK zone margin the keep-out ends at her bottom: the jaw passes ~4 mm beside her bottom edge at seat, self-test F1 4.8 mm).
// Override with the IK node parameter smtm_zones (JSON list like kDefaultZones).
//
// The model carries N parked box geoms zone_1..zone_N (generate_smtm_parts.py, contype 0 / conaffinity 126: the arm
// and gripper groups, never torso / head / floor — like right_wall). applyZones() moves + resizes them in a model.
// The same rule is implemented in Python in ~/judo/scripts/smtm_real/smtm_zones.py (executor checks).
#pragma once

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

namespace smtm_zones {

inline const char *kDefaultZones =
    R"([{"name": "under_row",
         "x_lo": ["near_min_x", -0.03, 0], "x_hi": ["fem_max_x", 0.0, 0],
         "y_lo": ["fem_min_y", 0.0, -0.125], "y_hi": ["fem_max_y", 0.0, 0.125],
         "z_lo": ["ground", 0.0, 0], "z_hi": ["near_min_z", -0.03, 0]},
        {"name": "under_female",
         "x_lo": ["near_min_x", 0.0, 0], "x_hi": ["near_max_x", 0.0, 0],
         "y_lo": ["fem_min_y", 0.0, -0.125], "y_hi": ["fem_max_y", 0.0, 0.125],
         "z_lo": ["near_min_z", -0.03, 0], "z_hi": ["near_min_z", -0.01, 0]}])";

struct Face {
  int anchor = -1;  // 0..5 = fem_min_x .. fem_max_z; 6 = ground; 7..12 = near_min_x .. near_max_z
  double off = 0, frac = 0;
};
struct Rule {
  std::string name;
  Face f[6];  // x_lo x_hi y_lo y_hi z_lo z_hi
};

inline std::vector<Rule> parse(const std::string &js, std::string *err = nullptr) {
  static const char *anchors[] = {"fem_min_x",  "fem_max_x",  "fem_min_y",  "fem_max_y",  "fem_min_z",
                                  "fem_max_z",  "ground",     "near_min_x", "near_max_x", "near_min_y",
                                  "near_max_y", "near_min_z", "near_max_z"};
  static const char *faces[] = {"x_lo", "x_hi", "y_lo", "y_hi", "z_lo", "z_hi"};
  std::vector<Rule> out;
  try {
    const auto j = nlohmann::json::parse(js);
    for (const auto &b : j) {
      Rule r;
      r.name = b.value("name", "zone");
      for (int k = 0; k < 6; ++k) {
        const auto &f = b.at(faces[k]);
        const std::string a = f.at(0).get<std::string>();
        for (int i = 0; i < 13; ++i)
          if (a == anchors[i]) r.f[k].anchor = i;
        if (r.f[k].anchor < 0) throw std::runtime_error("unknown anchor " + a);
        r.f[k].off = f.size() > 1 ? f.at(1).get<double>() : 0.0;
        r.f[k].frac = f.size() > 2 ? f.at(2).get<double>() : 0.0;
      }
      out.push_back(r);
    }
  } catch (const std::exception &e) {
    if (err) *err = e.what();
    out.clear();
  }
  return out;
}

// world AABB of the given geoms (those whose body sits above z = -5, i.e. placed) -> false when none placed
inline bool geomsAabb(const mjModel *m, const mjData *d, const std::vector<int> &geoms, double lo[3], double hi[3]) {
  bool any = false;
  for (int k = 0; k < 3; ++k) lo[k] = 1e9, hi[k] = -1e9;
  for (int g : geoms) {
    if (d->xpos[3 * m->geom_bodyid[g] + 2] < -5) continue;
    const double *c = m->geom_aabb + 6 * g, *h = c + 3, *R = d->geom_xmat + 9 * g, *p = d->geom_xpos + 3 * g;
    for (int i = 0; i < 3; ++i) {
      double ci = p[i], hi_i = 0;
      for (int j = 0; j < 3; ++j) {
        ci += R[3 * i + j] * c[j];
        hi_i += std::abs(R[3 * i + j]) * h[j];
      }
      lo[i] = std::min(lo[i], ci - hi_i);
      hi[i] = std::max(hi[i], ci + hi_i);
    }
    any = true;
  }
  return any;
}

// The female closest to point p (distance from p to each placed female's AABB). cur = the index chosen last time
// (-1 = none): it is kept unless another one is more than 1 cm closer. -> false when no female is placed.
inline bool nearestAabb(const mjModel *m, const mjData *d, const std::vector<std::vector<int>> &groups,
                        const double p[3], int &cur, double lo[3], double hi[3]) {
  int best = -1;
  double bd = 1e9, dcur = 1e9, l[3], h[3];
  for (size_t i = 0; i < groups.size(); ++i) {
    if (!geomsAabb(m, d, groups[i], l, h)) continue;
    double s = 0;
    for (int k = 0; k < 3; ++k) {
      const double e = std::max({l[k] - p[k], 0.0, p[k] - h[k]});
      s += e * e;
    }
    const double dist = std::sqrt(s);
    if (dist < bd) bd = dist, best = static_cast<int>(i);
    if (static_cast<int>(i) == cur) dcur = dist;
  }
  if (best < 0) return false;
  if (cur < 0 || dcur > 1e8 || bd < dcur - 0.01) cur = best;
  return geomsAabb(m, d, groups[cur], lo, hi);
}

// boxes: 6 numbers each (center xyz, half sizes xyz); empty when no female is placed.  nlo / nhi: the near_* AABB
// (nullptr = the row's AABB stands in)
inline std::vector<double> compute(const std::vector<Rule> &rules, const double lo[3], const double hi[3],
                                   const double *nlo = nullptr, const double *nhi = nullptr) {
  if (!nlo || !nhi) nlo = lo, nhi = hi;
  std::vector<double> out;
  for (const auto &r : rules) {
    double v[6];
    for (int k = 0; k < 6; ++k) {
      const Face &f = r.f[k];
      const int ax = k / 2;
      const double a = f.anchor == 6   ? 0.0
                       : f.anchor > 6 ? ((f.anchor - 7) % 2 ? nhi : nlo)[(f.anchor - 7) / 2]
                                      : (f.anchor % 2 ? hi : lo)[f.anchor / 2];
      v[k] = a + f.off + f.frac * (hi[ax] - lo[ax]);
    }
    for (int ax = 0; ax < 3; ++ax) out.push_back(0.5 * (v[2 * ax] + v[2 * ax + 1]));
    for (int ax = 0; ax < 3; ++ax) out.push_back(std::max(1e-3, 0.5 * std::abs(v[2 * ax + 1] - v[2 * ax])));
  }
  return out;
}

// the model's zone_1..zone_N box geoms (world body)
inline std::vector<int> zoneGeoms(const mjModel *m) {
  std::vector<int> z;
  for (int i = 1;; ++i) {
    const int g = mj_name2id(m, mjOBJ_GEOM, ("zone_" + std::to_string(i)).c_str());
    if (g < 0) break;
    z.push_back(g);
  }
  return z;
}

// move + resize zone geoms in m to boxes (the rest parked far below); call mj_kinematics afterwards
inline void applyZones(mjModel *m, const std::vector<int> &zg, const std::vector<double> &boxes) {
  for (size_t i = 0; i < zg.size(); ++i) {
    const int g = zg[i];
    const bool on = 6 * (i + 1) <= boxes.size();
    for (int k = 0; k < 3; ++k) {
      m->geom_pos[3 * g + k] = on ? boxes[6 * i + k] : (k == 2 ? -10.0 : 0.0);
      m->geom_size[3 * g + k] = on ? boxes[6 * i + 3 + k] : 0.001;
      m->geom_aabb[6 * g + k] = 0;
      m->geom_aabb[6 * g + 3 + k] = m->geom_size[3 * g + k];
    }
    const double *s = m->geom_size + 3 * g;
    m->geom_rbound[g] = std::sqrt(s[0] * s[0] + s[1] * s[1] + s[2] * s[2]);
  }
  // The world body's bounding-volume tree was built at compile time around the parked boxes: without this the
  // broadphase culls the moved zones and mj_collision never reports them (2026-12-14). Zone leaves get their
  // box; inner nodes cover everything (the floor plane makes some of them infinite anyway).
  const int a = m->body_bvhadr[0], n = m->body_bvhnum[0];
  for (int i = a; i < a + n; ++i) {
    const int g = m->bvh_nodeid[i];
    double *bb = m->bvh_aabb + 6 * i;
    if (g < 0) {
      bb[0] = bb[1] = bb[2] = 0;
      bb[3] = std::max(bb[3], 1e3), bb[4] = std::max(bb[4], 1e3), bb[5] = std::max(bb[5], 1e3);
      continue;
    }
    for (int z : zg)
      if (z == g)
        for (int k = 0; k < 3; ++k) bb[k] = m->geom_pos[3 * g + k], bb[3 + k] = m->geom_size[3 * g + k];
  }
}

}  // namespace smtm_zones
