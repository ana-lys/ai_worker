#!/usr/bin/env python3
# Copyright 2024 ROBOTIS CO., LTD.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Execute the glued excitation sequence on the REAL robot and record
/joint_states throughout, for dynamic parameter identification.

This commands real hardware. Control is direct topic-based position
streaming, publishing to the EXACT topics ffw_ik_solver_teleop.cpp uses
(confirmed working against this robot's real controllers -- an earlier
version of this file guessed at /arm_l_controller/joint_trajectory etc.
based on the ros2_control yaml naming, which turned out not to have a
matched subscriber on this deployment; these are the real, live topic
names, not derived from config):
  /leader/joint_trajectory_command_broadcaster_left/joint_trajectory
  /leader/joint_trajectory_command_broadcaster_right/joint_trajectory
  /leader/joystick_controller_right/joint_trajectory   (lift)

An earlier version used FollowJointTrajectory action goals with dense
multi-point trajectories, chunked into 5-30s pieces. That produced a
visible jerk at every chunk boundary (each new goal let the controller's
own internal interpolation decide the splice, which needn't be smooth
across a goal handoff) and made the tracking-error check depend on
*assuming* a commanded shape the controller might not actually be
following. Streaming one point at a time, continuously, removes both
problems: there are no chunk boundaries at all, and "commanded position"
is unambiguously "whatever was last published" -- no assumption needed.

Sequence:
  1. Wait for /joint_states.
  2. Move lift_joint slowly to LIFT_PRESET (0.0 -- the MJCF's own "home"
     keyframe value; config/poses.txt has no lift field to read this
     from, so this is a fixed constant, not loaded from a file).
  3. Move both arms from their current real position to
     trajectory_sequence.json's first segment's start pose, along a path
     that is collision-checked before anything moves.
  4. Stream the full glued sequence (16 Fourier segments + 15 quintic
     transitions) as a continuous 100Hz position stream.

Throughout ALL of the above, a 50Hz safety timer independently checks,
using the ACTUAL subscribed /joint_states (not the commanded positions):
  - Live self-collision distance (mj_forward on the real pose) must stay
    >= CLEARANCE_MIN_M (0.1m), matching excitation_trajectory_search.
  - Commanded vs. actually-subscribed position, per joint, must stay
    within TRACKING_ERROR_RAD (0.4 rad).
  - Watchdog: /joint_states must not go stale for more than
    WATCHDOG_TIMEOUT_S (0.5s).
Any violation halts immediately: the streaming loop stops publishing
(each message's tiny PUBLISH_LOOKAHEAD_S look-ahead means the robot
coasts to a stop within ~20ms of the last command, then holds -- no
goal-cancellation needed the way the action-based version required).

Step 3 in detail (checked approach to the begin pose):
The move to the sequence's begin pose is the only motion in this run whose
path does NOT come from trajectory_sequence.json, so it was the only part
nothing had verified. It used to be a straight joint-space interpolation
of all 14 arm joints -- each joint moving independently, nothing checking
that the arms missed each other, the body, or the table on the way.

ApproachPlanner replaces that, and runs BEFORE any command is published:
  1. It plans the direct interpolation and checks the WHOLE path, sampled
     at the rate the path will actually be streamed (APPROACH_SAMPLE_DT =
     CONTROL_DT, i.e. 100Hz), against the same CLEARANCE_MIN_M (0.1m) rule
     excitation_trajectory_search used on the sequence itself, plus every
     joint's real range.
  2. If any sample violates that rule, it re-plans through one
     intermediate pose drawn from the sequence's own poses -- every one of
     which the generator already proved collision-free at 0.1m -- and
     re-checks all the resulting legs.
  3. That repeats, allowing one more intermediate pose each attempt, up to
     MAX_APPROACH_ATTEMPTS (5): attempt 1 = direct, attempt 5 = up to 4
     intermediate poses.
  4. If no safe path is found in those attempts, it FAILS SAFE: nothing at
     all is published, no motor moves, and the run exits with an error
     naming the geom pair and the time that came closest to violating.
     For a joint-limit failure it names the joint and its limit instead. Move
     the real arms away from whatever was named and run again.

The check itself is mj_kinematics + mj_comPos + mj_collision on the loaded
model -- never mj_step, nothing here integrates anything. That produces the
same contact set the 50Hz safety timer's mj_forward does, at roughly 1/12
the cost, which is what makes checking thousands of samples up front
practical. It uses its own private MjData, so it cannot race the safety
timer or the GUI, which share the recorder's.

Two consequences worth knowing:
  - Attempt 1 IS the direct interpolation, so an already-safe path is
    neither slowed down nor lengthened by any of this.
  - Every leg ends at rest except the last, which ends at the velocity the
    main sequence itself starts with -- so the handoff into segment 1 is
    continuous in position AND velocity, with or without intermediate
    poses.

--plan-only exercises all of the above without touching ROS or the robot:
it takes a start pose (--from-pose, or --from-joint-states to read the
real arms read-only) and prints exactly what the planner decided, which
is the way to check a real starting pose before committing to a run.

Average and worst-joint tracking error are logged every second throughout
the run, not just checked silently against the threshold.

/joint_states is recorded to a CSV throughout (position, velocity, effort
for EVERY joint in the message, not just the 14 excitation joints), from
the moment the script starts, independent of which phase is executing --
including whatever was captured before a halt, which is kept, not
discarded. The combined CSV is flushed every second, and the same rows are
also split into one CSV per segment under <out>_segments/ (00_setup.csv,
01_fourier_seed<N>.csv, 02_transition.csv, ...). Each segment file is closed
the moment the next segment starts, and index.csv gains a row for it right
then, so a finished segment can be analysed while the rest of the run is
still going. A segment cut short by a halt or Ctrl-C is marked "partial" in
index.csv.

Usage:
    # Check a starting pose WITHOUT touching ROS or the robot (no node, no
    # publishers, pure kinematics) -- this is how to vet a real pose first:
    scripts/.venv/bin/python3 record_calibration_run.py --plan-only \
        --from-joint-states
    scripts/.venv/bin/python3 record_calibration_run.py --plan-only \
        --from-pose "-1.4768,0.6093,0.8379,-1.0143,0.7808,0.4616,0.8721,-1.5481,-2.3982,0.9105,-0.1567,-0.0938,-0.4292,-1.0956"

    # The real run (commands real hardware):
    scripts/.venv/bin/python3 record_calibration_run.py \
        [--sequence path/to/trajectory_sequence.json] \
        [--out path/to/recording.csv] \
        [--no-gui]

ROS_DOMAIN_ID / ROS_LOCALHOST_ONLY are logged at startup: hardware_mode:=
false in a launch file does NOT isolate this process from a real robot,
only those variables do. --allow-unverified-approach skips the collision
check on the move to the begin pose, reproducing the pre-planner
behaviour; it is not meant for use with the robot powered on.
"""
import argparse
import csv
import json
import os
import sys
import threading
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
from builtin_interfaces.msg import Duration as DurationMsg

SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_SEQUENCE_PATH = SCRIPT_DIR / "trajectory_sequence.json"
SCENE_PATH = SCRIPT_DIR.parent / "3rd_party" / "robotis_ffw" / "scene_inverse_kinematic.xml"

ARM_L_JOINTS = [f"arm_l_joint{i}" for i in range(1, 8)]
ARM_R_JOINTS = [f"arm_r_joint{i}" for i in range(1, 8)]
ALL_EXCITATION_JOINTS = ARM_L_JOINTS + ARM_R_JOINTS
LIFT_JOINT = "lift_joint"

# Confirmed live on this robot (user-verified via the spacemouse
# controller, which publishes to these exact topics) -- NOT derived from
# ros2_control yaml naming, which guessed /arm_l_controller/joint_trajectory
# etc. and had no matched subscriber on this deployment.
ARM_L_TOPIC = "/leader/joint_trajectory_command_broadcaster_left/joint_trajectory"
ARM_R_TOPIC = "/leader/joint_trajectory_command_broadcaster_right/joint_trajectory"
LIFT_TOPIC = "/leader/joystick_controller_right/joint_trajectory"

LIFT_PRESET = 0.0  # per user: "zero or whatever" -- matches the MJCF home keyframe
LIFT_MAX_VEL = 0.02        # m/s, conservative, for the slow initial lift move
ARM_INTERP_MAX_VEL = 0.15  # rad/s, conservative, for the slow move to the begin pose
MIN_MOVE_DURATION_S = 3.0

CLEARANCE_MIN_M = 0.1     # same constant used throughout excitation_trajectory_search
TRACKING_ERROR_RAD = 0.4  # raised from 0.1 -- controller tuning is separate work; this
                          # run only needs to record real /joint_states, so the check
                          # just needs to catch a genuinely stuck/faulted joint, not
                          # penalize an under-tuned controller's lag behind the reference
                          # (observed lag scales with commanded velocity, up to ~0.73 rad/s
                          # at points in this excitation trajectory -- not a fault)
WATCHDOG_TIMEOUT_S = 0.5  # /joint_states must not go stale for longer than this

CONTROL_DT = 0.01              # 100 Hz publish/command rate
PUBLISH_LOOKAHEAD_S = 2 * CONTROL_DT  # small buffer, not an instantaneous step target
SAFETY_TICK_S = 0.02           # 50 Hz safety monitor
REPORT_PERIOD_S = 1.0          # avg/worst tracking-error log interval
SUBSCRIBER_WAIT_TIMEOUT_S = 5.0

# --- Checked approach to the sequence's begin pose ---------------------
# Stage 3 used to be a straight joint-space interpolation of all 14 arm
# joints from wherever the robot happened to be. Nothing checked it: the
# joints were interpolated independently, so nothing guaranteed the arms
# missed each other, the body, or the table on the way. ApproachPlanner
# checks that interpolation FIRST, exactly the way
# excitation_trajectory_search checked the sequence itself (same
# CLEARANCE_MIN_M, same 0.1m rule), and if it is not safe routes the path
# through intermediate poses taken from the sequence's own poses.
MAX_APPROACH_ATTEMPTS = 5     # user spec: at most 5 tries to find a safe path.
                              # Attempt k allows k-1 intermediate poses, so attempt 1
                              # is the old direct interpolation and attempt 5 allows 4.
APPROACH_LEG_CHECK_BUDGET = 60   # distinct leg checks a single attempt may spend before
                                 # it gives up and the next attempt (more waypoints) runs
APPROACH_TOTAL_CHECK_BUDGET = 240  # hard cap on distinct leg checks across all attempts
APPROACH_VIA_SEPARATION = 0.05   # rad, per-joint max-abs: two poses closer than this are
                                 # treated as the same pose (used to thin the via pool and
                                 # to skip candidates indistinguishable from start/goal)
APPROACH_SAMPLE_DT = CONTROL_DT  # check the approach path at the rate it will be streamed
APPROACH_START_SNAP_RAD = 0.002  # a START joint at most this far past a limit is snapped onto
                                 # the limit before planning. A joint parked on its hardware end
                                 # stop reads a count or two over (arm_r_joint2 rests at +1 count,
                                 # 1.2e-5 rad, above its 0.0 limit); ~0.1 deg, ~170 counts. The
                                 # first command then moves that joint by at most this much,
                                 # inward. Anything further out still refuses to plan.
APPROACH_LIMIT_TOL = 1e-9        # rad of slack when checking joint limits (a quintic can
                                 # land a hair outside by floating-point rounding alone)
APPROACH_CLEARANCE_REPORT_M = 0.2  # name the geom pair in logs only when a leg came this
                                   # close; farther apart and the pair is noise

# GUI (runs in a background thread -- see start_gui()): real robot
# rendered normally from /joint_states; commanded pose shown as marker +
# displacement-vector overlays (same technique excitation_preview.py and
# play_trajectory_sequence.py use for contact markers), plus an on-screen
# HUD with phase/segment/progress/tracking-error info.
GUI_RENDER_HZ = 30.0
GUI_MARKER_RADIUS = 0.015
GUI_VEC_MIN_ERR = 0.001
GUI_VEC_WIDTH_MIN = 0.003
GUI_VEC_WIDTH_MAX = 0.015
GUI_VEC_ERR_SATURATE = 0.6  # matches TRACKING_ERROR_RAD's scale


def quintic_s(u):
    u = np.clip(u, 0.0, 1.0)
    return 10 * u**3 - 15 * u**4 + 6 * u**5


def quintic_blend_matched(q0, v0, q1, v1, t, duration):
    """Quintic polynomial matching POSITION AND VELOCITY at both
    endpoints (boundary acceleration fixed at zero), evaluated at t in
    [0, duration]. Standard closed-form quintic-with-boundary-velocity.

    quintic_s() above assumes v0=v1=0 -- fine for a
    smooth stop, but wrong for handing off into a trajectory that starts
    moving at t=0 (e.g. a Fourier segment's own nonzero initial
    velocity). Using the zero-velocity blend there commands an
    instantaneous velocity step at the handoff that no real servo can
    produce, which showed up as a real tracking-error halt on the joint
    with the largest such step (confirmed: arm_r_joint6, v(0)=0.48 rad/s,
    while the interpolation phase was ending at v=0)."""
    t = np.clip(t, 0.0, duration)
    T = duration
    c0, c1, c2 = q0, v0, 0.0
    c3 = (20 * (q1 - q0) - (8 * v1 + 12 * v0) * T) / (2 * T**3)
    c4 = (30 * (q0 - q1) + (14 * v1 + 16 * v0) * T) / (2 * T**4)
    c5 = (12 * (q1 - q0) - (6 * v1 + 6 * v0) * T) / (2 * T**5)
    return c0 + c1 * t + c2 * t**2 + c3 * t**3 + c4 * t**4 + c5 * t**5


def quintic_blend_matched_vec(q0, v0, q1, v1, t, duration):
    """quintic_blend_matched above, applied elementwise to whole joint
    vectors (14 arm joints in one call). Same coefficients, same c2=0 --
    identical to calling the scalar version per joint, kept as one
    vectorized function because ApproachPlanner evaluates it thousands of
    times and because it lets the verified path and the streamed path be
    literally the same code, not two implementations that agree by hand.

    t is a scalar here (all 14 joints share one timeline); q0/v0/q1/v1 are
    (n,) arrays. Returns a (n,) array."""
    t = min(max(t, 0.0), duration)
    T = duration
    c3 = (20 * (q1 - q0) - (8 * v1 + 12 * v0) * T) / (2 * T**3)
    c4 = (30 * (q0 - q1) + (14 * v1 + 16 * v0) * T) / (2 * T**4)
    c5 = (12 * (q1 - q0) - (6 * v1 + 6 * v0) * T) / (2 * T**5)
    return q0 + v0 * t + c3 * t**3 + c4 * t**4 + c5 * t**5


def fmt_clearance(x):
    """Clearance for logs. MuJoCo reports +inf for pairs farther apart
    than the model's margin, which prints as 'infm' otherwise."""
    if x is None or not np.isfinite(x):
        return "no contact within margin"
    return f"{x:.4f}m"


class HaltRequested(Exception):
    """Raised internally to unwind out of the sequencing logic on a safety halt."""
    def __init__(self, reason):
        super().__init__(reason)
        self.reason = reason


class Sequence:
    """Same segment-walking logic as play_trajectory_sequence.py."""

    def __init__(self, path):
        with open(path) as f:
            data = json.load(f)
        self.segments = data["segments"]
        self.total_duration = data["total_duration_s"]
        self.n_fourier = sum(1 for s in self.segments if s["type"] == "fourier")
        self.n_transition = sum(1 for s in self.segments if s["type"] == "transition")

        self._bounds = []
        # Human-facing ordinal within its own kind: "fourier 4/16",
        # "transition 3/15", not just "segment 7/31".
        self._ordinal = []
        n_f = n_t = 0
        t = 0.0
        for seg in self.segments:
            d = seg["duration_s"]
            self._bounds.append((t, t + d))
            if seg["type"] == "fourier":
                n_f += 1
                self._ordinal.append(n_f)
            else:
                n_t += 1
                self._ordinal.append(n_t)
            t += d

    @staticmethod
    def _eval_fourier(joint, t):
        q = joint["q0"]
        a, b = joint["a"], joint["b"]
        for k in range(1, len(a) + 1):
            wt = k * joint["wf"] * t + joint["phase"]
            q += a[k - 1] / (k * joint["wf"]) * np.sin(wt) - b[k - 1] / (k * joint["wf"]) * np.cos(wt)
        return float(np.clip(q, joint["lo"], joint["hi"]))

    @staticmethod
    def _eval_fourier_velocity(joint, t):
        """d/dt of _eval_fourier. Not clamp-aware (matches _eval_fourier's
        own clip only in the sense that both use the raw formula; if a
        joint were sitting exactly on its position limit the true velocity
        there would be zero, not this value -- a known, accepted
        simplification, same rigor level as the rest of this class)."""
        v = 0.0
        a, b = joint["a"], joint["b"]
        for k in range(1, len(a) + 1):
            wt = k * joint["wf"] * t + joint["phase"]
            v += a[k - 1] * np.cos(wt) + b[k - 1] * np.sin(wt)
        return float(v)

    def pose_at(self, t_local):
        t_local = min(max(t_local, 0.0), self.total_duration)
        for seg, (t0, t1) in zip(self.segments, self._bounds):
            if t_local <= t1 or seg is self.segments[-1]:
                t_in_seg = t_local - t0
                if seg["type"] == "fourier":
                    return np.array([self._eval_fourier(j, t_in_seg) for j in seg["joints"]])
                elif seg["type"] == "transition":
                    q_start = np.array(seg["q_start"])
                    q_end = np.array(seg["q_end"])
                    # v_start/v_end are absent in an old sequence file
                    # generated before the C++ generator emitted them --
                    # fall back to a zero-velocity blend for those.
                    v_start = np.array(seg.get("v_start", np.zeros_like(q_start)))
                    v_end = np.array(seg.get("v_end", np.zeros_like(q_end)))
                    return quintic_blend_matched(q_start, v_start, q_end, v_end,
                                                  t_in_seg, seg["duration_s"])
        raise RuntimeError("pose_at fell through")

    def velocity_at(self, t_local):
        """Same segment lookup as pose_at, but the time-derivative --
        used to match velocity (not just position) at a phase boundary,
        so the real servo is never asked for an instantaneous velocity
        step it physically can't produce."""
        t_local = min(max(t_local, 0.0), self.total_duration)
        eps = 1e-4
        for seg, (t0, t1) in zip(self.segments, self._bounds):
            if t_local <= t1 or seg is self.segments[-1]:
                t_in_seg = t_local - t0
                if seg["type"] == "fourier":
                    return np.array([self._eval_fourier_velocity(j, t_in_seg) for j in seg["joints"]])
                elif seg["type"] == "transition":
                    q_start = np.array(seg["q_start"])
                    q_end = np.array(seg["q_end"])
                    v_start = np.array(seg.get("v_start", np.zeros_like(q_start)))
                    v_end = np.array(seg.get("v_end", np.zeros_like(q_end)))
                    duration = seg["duration_s"]
                    # quintic_blend_matched has no closed-form derivative
                    # wired up here -- central difference is plenty
                    # accurate for a smooth quintic and keeps one
                    # position formula as the single source of truth.
                    t_hi = min(t_in_seg + eps, duration)
                    t_lo = max(t_in_seg - eps, 0.0)
                    q_hi = quintic_blend_matched(q_start, v_start, q_end, v_end, t_hi, duration)
                    q_lo = quintic_blend_matched(q_start, v_start, q_end, v_end, t_lo, duration)
                    return (q_hi - q_lo) / (t_hi - t_lo)
        raise RuntimeError("velocity_at fell through")

    def segment_index_at(self, t_local):
        """Index into self.segments of whichever segment t_local falls in --
        same boundary rule as pose_at."""
        t_local = min(max(t_local, 0.0), self.total_duration)
        for idx, (t0, t1) in enumerate(self._bounds):
            if t_local <= t1:
                return idx
        return len(self.segments) - 1

    def segment_file_stem(self, idx):
        """Per-segment CSV name: '03_fourier_seed291', '04_transition'.
        Numbered by position in the whole sequence so the files sort in run
        order."""
        seg = self.segments[idx]
        if seg["type"] == "fourier":
            return f"{idx + 1:02d}_fourier_seed{seg['seed']}"
        return f"{idx + 1:02d}_transition"

    def segment_info_at(self, t_local):
        """Returns a human-facing label for whichever segment t_local
        falls in, e.g. 'fourier 4/16 (seed 291)' or 'transition 3/15'."""
        t_local = min(max(t_local, 0.0), self.total_duration)
        for idx, (seg, (t0, t1)) in enumerate(zip(self.segments, self._bounds)):
            if t_local <= t1 or seg is self.segments[-1]:
                ordinal = self._ordinal[idx]
                if seg["type"] == "fourier":
                    return f"fourier {ordinal}/{self.n_fourier} (seed {seg['seed']})"
                else:
                    return f"transition {ordinal}/{self.n_transition}"
        return "?"


class ApproachPlanningFailed(RuntimeError):
    """Raised when no collision-free approach path was found within
    MAX_APPROACH_ATTEMPTS. Carries the per-attempt diagnostics so the
    operator gets told what was tried and how close it came, not just
    "failed"."""

    def __init__(self, message, diagnostics=None):
        super().__init__(message)
        self.diagnostics = list(diagnostics or [])


class _BudgetExhausted(Exception):
    """Internal: an attempt spent its leg-check budget before finding a
    path. Not an error -- the next attempt (which allows more
    intermediate poses) gets a fresh budget."""

    def __init__(self, scope):
        super().__init__(scope)
        self.scope = scope  # "attempt" or "total"


class ApproachLeg:
    """One segment of the approach path: a velocity-matched quintic from
    q_from (at rest) to q_to, taking `duration` seconds. Also the record
    of what the collision check found along it -- an ApproachLeg that
    fails its check is still a valid object (ok=False, with the reason),
    which is what makes the failure diagnostics possible.

    Every leg STARTS at rest (v_from is always zero): the arms are
    stationary when the approach begins, and each intermediate pose is a
    deliberate stop, not a fly-through. Only the final leg ends at the
    main sequence's own starting velocity, which is the whole point of
    using the velocity-matched blend here."""

    def __init__(self, q_from, q_to, v_to, duration, label,
                 min_clearance=None, clearance_pair=None,
                 ok=True, fail_reason=None, fail_kind=None):
        self.q_from = np.asarray(q_from, dtype=float)
        self.q_to = np.asarray(q_to, dtype=float)
        self.v_from = np.zeros_like(self.q_from)
        self.v_to = np.asarray(v_to, dtype=float)
        self.duration = float(duration)
        self.label = label
        self.min_clearance = min_clearance
        self.clearance_pair = clearance_pair
        self.ok = ok
        self.fail_reason = fail_reason
        self.fail_kind = fail_kind  # "collision" | "limit"
        self.max_disp = (float(np.max(np.abs(self.q_to - self.q_from)))
                         if self.q_from.size else 0.0)

    def position_at(self, t):
        """EXACTLY the function the collision check sampled -- the
        verified path and the commanded path are the same code."""
        return quintic_blend_matched_vec(self.q_from, self.v_from, self.q_to, self.v_to,
                                         t, self.duration)


class ApproachPlan:
    """A checked path from the arms' current pose to the sequence's begin
    pose: one leg, or several legs separated by intermediate poses."""

    def __init__(self, legs, attempt, max_attempts, legs_checked, cache_hits):
        self.legs = list(legs)
        self.attempt = attempt
        self.max_attempts = max_attempts
        self.legs_checked = legs_checked
        self.cache_hits = cache_hits

    @property
    def total_duration(self):
        return sum(leg.duration for leg in self.legs)

    @property
    def min_clearance(self):
        vals = [leg.min_clearance for leg in self.legs if leg.min_clearance is not None]
        return min(vals) if vals else None

    @property
    def n_via(self):
        return len(self.legs) - 1

    def describe(self):
        """Multi-line, log-ready."""
        lines = [f"Approach plan: {len(self.legs)} leg(s), {self.n_via} intermediate pose(s), "
                 f"{self.total_duration:.1f}s of motion, "
                 f"worst clearance {fmt_clearance(self.min_clearance)} "
                 f"(threshold {CLEARANCE_MIN_M:.4f}m)"]
        lines.append(f"  found on attempt {self.attempt}/{self.max_attempts} "
                     f"({self.legs_checked} path(s) collision-checked, {self.cache_hits} reused)")
        for i, leg in enumerate(self.legs, 1):
            clr = fmt_clearance(leg.min_clearance)
            if leg.clearance_pair and leg.min_clearance is not None \
                    and leg.min_clearance < APPROACH_CLEARANCE_REPORT_M:
                clr += f" ({leg.clearance_pair})"
            lines.append(f"  leg {i}/{len(self.legs)}: {leg.label}")
            lines.append(f"      {leg.duration:.1f}s, max joint travel {leg.max_disp:.3f} rad, "
                         f"min clearance {clr}")
        if self.n_via:
            lines.append("  Each intermediate pose is a full stop (the arms come to rest "
                         "there), so the whole path takes longer than one straight move "
                         "would. That is the price of a path that is actually checked.")
        return "\n".join(lines)


class ApproachPlanner:
    """Plans and collision-checks the move from the arms' current pose to
    trajectory_sequence.json's begin pose.

    Replaces a straight joint-space interpolation of all 14 arm joints
    with one that is checked before a single command is published. The
    check is the same one the sequence generator used on its own
    transitions: write the pose into qpos, then
    mj_kinematics + mj_comPos + mj_collision (identical contact set to
    mj_forward, ~11x cheaper -- measured), and reject anything closer
    than CLEARANCE_MIN_M. Never mj_step: nothing here integrates or
    simulates.

    Search strategy, per the operator's spec: attempt 1 tries the plain
    interpolation (zero intermediate poses); if it is not safe, each later
    attempt allows one more intermediate pose drawn from the sequence's
    own poses, up to MAX_APPROACH_ATTEMPTS. If none is safe, planning
    raises and the caller aborts BEFORE ANY MOTION.

    Intermediate poses come from the sequence itself (segment starts,
    midpoints and ends) rather than from a random sampler, because every
    one of those poses is already known to be collision-free: the
    generator rejected any trajectory that came within CLEARANCE_MIN_M,
    so the poses the accepted sequence passes through are safe by
    construction. A randomly generated waypoint would have to be checked
    from scratch and could easily be worse than both endpoints.

    This class owns a private MjData. It must never touch the
    CalibrationRecorder's -- that one is shared with the 50Hz safety
    timer, and the GUI thread has its own again.
    """

    START_KEY = -2  # node keys: -2 = current real pose, -1 = sequence begin pose,
    GOAL_KEY = -1   # >= 0 = index into the pose pool

    def __init__(self, model, sequence, min_clearance=CLEARANCE_MIN_M,
                 sample_dt=APPROACH_SAMPLE_DT, lift=LIFT_PRESET,
                 limit_tol=APPROACH_LIMIT_TOL):
        self.model = model
        self.sequence = sequence
        self.min_clearance = min_clearance
        self.sample_dt = sample_dt
        self.lift = lift
        self.limit_tol = limit_tol

        self.data = mujoco.MjData(model)
        self._qposadr = np.array([
            model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)]
            for name in ALL_EXCITATION_JOINTS
        ])
        self._lift_qposadr = model.jnt_qposadr[
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, LIFT_JOINT)]

        self.lo, self.hi = self._read_joint_limits()
        self._pose_pool = self._build_pose_pool()

        self._leg_cache = {}      # (a_key, b_key, final) -> ApproachLeg
        self._checks = 0          # distinct legs collision-checked, whole plan() call
        self._attempt_checks = 0  # distinct legs collision-checked, this attempt
        self._cache_hits = 0
        self._start_q = None
        self._goal_q = None
        self._goal_vel = None

    # -- limits and the intermediate-pose pool --------------------------

    def _read_joint_limits(self):
        """Hard joint limits, from the MJCF (the model the real controller
        enforces), and cross-checked against the sequence's own excitation
        box. The two are equal for this sequence -- the generator built it
        from these limits -- so a mismatch means the sequence and the
        model have drifted apart, which is worth refusing to plan over."""
        lo = []
        hi = []
        for name in ALL_EXCITATION_JOINTS:
            jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if jid < 0:
                raise RuntimeError(f"joint {name} not found in the MuJoCo model")
            if not self.model.jnt_limited[jid]:
                raise RuntimeError(f"joint {name} is unlimited in the model -- the approach "
                                   f"path cannot be range-checked, refusing to plan")
            r = self.model.jnt_range[jid]
            lo.append(r[0])
            hi.append(r[1])

        fourier = [s for s in self.sequence.segments if s["type"] == "fourier"]
        if not fourier:
            raise RuntimeError("sequence has no fourier segments -- nothing to plan towards")
        names = [j["name"] for j in fourier[0]["joints"]]
        if names != ALL_EXCITATION_JOINTS:
            raise RuntimeError(f"sequence joint order {names} does not match "
                               f"{ALL_EXCITATION_JOINTS}")
        seq_lo = np.array([j["lo"] for j in fourier[0]["joints"]], dtype=float)
        seq_hi = np.array([j["hi"] for j in fourier[0]["joints"]], dtype=float)
        for seg in fourier[1:]:
            if [j["name"] for j in seg["joints"]] != names:
                raise RuntimeError("fourier segments disagree on joint order")
        out = np.array(lo), np.array(hi)
        if np.any(seq_lo < out[0] - 1e-6) or np.any(seq_hi > out[1] + 1e-6):
            raise RuntimeError("the sequence's excitation box is wider than the model's "
                               "joint limits -- refusing to plan over it")
        return out

    def _build_pose_pool(self):
        """Poses the sequence itself passes through: every fourier
        segment's start/mid/end and every transition's midpoint. All are
        collision-free (the generator checked at CLEARANCE_MIN_M), so they
        are usable as intermediate poses without any extra validation.
        Deduplicated at APPROACH_VIA_SEPARATION, keeping the earliest
        label, so the search is not handed 30 copies of the same pose."""
        entries = []
        t = 0.0
        for seg in self.sequence.segments:
            d = seg["duration_s"]
            if seg["type"] == "fourier":
                fracs = (0.0, 0.5, 1.0)
            else:
                fracs = (0.5,)
            for frac in fracs:
                entries.append(t + frac * d)
            t += d

        pool = []
        for tt in entries:
            q = self.sequence.pose_at(tt)
            if any(np.max(np.abs(q - kept[1])) < APPROACH_VIA_SEPARATION for kept in pool):
                continue
            pool.append((tt, q, f"t={tt:.1f}s [{self.sequence.segment_info_at(tt)}]"))
        return pool

    # -- graph helpers --------------------------------------------------

    def _node_q(self, key):
        if key == self.START_KEY:
            return self._start_q
        if key == self.GOAL_KEY:
            return self._goal_q
        return self._pose_pool[key][1]

    def _node_label(self, key):
        if key == self.START_KEY:
            return "current arm pose"
        if key == self.GOAL_KEY:
            return "sequence begin pose (t=0.0s)"
        return self._pose_pool[key][2]

    def _via_candidates(self, start_q, goal_q):
        """Pool indices usable as intermediate poses -- everything except
        poses indistinguishable from the start or the goal (those would
        just add a redundant stop). Unordered: the order the search tries
        them in is decided by _ordered_candidates(), which knows which node
        it is expanding from."""
        cands = []
        for i, (_t, q, _lbl) in enumerate(self._pose_pool):
            if np.max(np.abs(q - start_q)) < APPROACH_VIA_SEPARATION:
                continue
            if np.max(np.abs(q - goal_q)) < APPROACH_VIA_SEPARATION:
                continue
            cands.append(i)
        return cands

    def _ordered_candidates(self, node_key):
        q_node = self._node_q(node_key)
        cands = []
        for i in self._via_candidates(self._start_q, self._goal_q):
            if i == node_key:
                continue
            q_cand = self._pose_pool[i][1]
            # Prefer the intermediate pose that costs least extra travel
            # from this node, measured in max-abs joint space -- the same
            # metric the leg duration is computed from.
            cost = np.max(np.abs(q_node - q_cand)) + np.max(np.abs(q_cand - self._goal_q))
            cands.append((float(cost), i))
        cands.sort()
        return [i for _c, i in cands]

    def _geom_name(self, geom_id):
        name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, geom_id)
        return name if name else f"geom{geom_id}"

    # -- the actual check -----------------------------------------------

    def _verify(self, q_from, q_to, v_to, duration, label):
        """Sample the leg at the rate it will be streamed and check every
        sample. Joint limits first (cheap), then collision. Returns an
        ApproachLeg either way; ok says which."""
        n = int(np.ceil(duration / self.sample_dt)) + 1
        n = max(n, 2)
        worst = np.inf
        worst_pair = None

        for i in range(n):
            t = duration * i / (n - 1)
            q = quintic_blend_matched_vec(q_from, np.zeros_like(q_from), q_to, v_to, t, duration)

            below = np.where(q < self.lo - self.limit_tol)[0]
            above = np.where(q > self.hi + self.limit_tol)[0]
            if below.size or above.size:
                idx = int(below[0]) if below.size else int(above[0])
                side = "below" if below.size else "above"
                reason = (f"{ALL_EXCITATION_JOINTS[idx]} reaches {q[idx]:+.4f} rad at "
                          f"t={t:.2f}s of {duration:.1f}s, {side} its limit "
                          f"[{self.lo[idx]:+.4f}, {self.hi[idx]:+.4f}]")
                return ApproachLeg(q_from, q_to, v_to, duration, label,
                                   min_clearance=worst, clearance_pair=worst_pair,
                                   ok=False, fail_reason=reason, fail_kind="limit")

            # Same three calls the generator's own transition check uses;
            # never mj_forward/mj_step. Verified contact-for-contact
            # identical to mj_forward, at ~1/12 the cost.
            self.data.qpos[self._qposadr] = q
            self.data.qpos[self._lift_qposadr] = self.lift
            mujoco.mj_kinematics(self.model, self.data)
            mujoco.mj_comPos(self.model, self.data)
            mujoco.mj_collision(self.model, self.data)

            for ci in range(self.data.ncon):
                c = self.data.contact[ci]
                if c.dist < worst:
                    worst = float(c.dist)
                    worst_pair = (f"{self._geom_name(c.geom1)} <-> {self._geom_name(c.geom2)}")
                if c.dist < self.min_clearance:
                    reason = (f"clearance {c.dist:.4f}m at t={t:.2f}s of {duration:.1f}s "
                              f"({worst_pair}), below the {self.min_clearance:.4f}m "
                              f"threshold")
                    return ApproachLeg(q_from, q_to, v_to, duration, label,
                                       min_clearance=worst, clearance_pair=worst_pair,
                                       ok=False, fail_reason=reason, fail_kind="collision")

        return ApproachLeg(q_from, q_to, v_to, duration, label,
                           min_clearance=worst, clearance_pair=worst_pair, ok=True)

    def _leg_for(self, a_key, b_key, final):
        """The checked leg a->b. Cached on (a, b, final): complete,
        because every leg starts at rest and only the final leg ends at
        the sequence's starting velocity. A cache hit costs nothing and
        does not count against the budget, which is what lets attempt k+1
        reuse everything attempt k already proved safe."""
        cache_key = (a_key, b_key, final)
        if cache_key in self._leg_cache:
            self._cache_hits += 1
            return self._leg_cache[cache_key]

        if self._attempt_checks >= APPROACH_LEG_CHECK_BUDGET:
            raise _BudgetExhausted("attempt")
        if self._checks >= APPROACH_TOTAL_CHECK_BUDGET:
            raise _BudgetExhausted("total")
        self._attempt_checks += 1
        self._checks += 1

        q_a = self._node_q(a_key)
        q_b = self._node_q(b_key)
        v_b = self._goal_vel if final else np.zeros_like(q_b)
        max_disp = float(np.max(np.abs(q_b - q_a)))
        duration = max(MIN_MOVE_DURATION_S, max_disp / ARM_INTERP_MAX_VEL)
        label = f"{self._node_label(a_key)}  ->  {self._node_label(b_key)}"

        leg = self._verify(q_a, q_b, v_b, duration, label)
        self._leg_cache[cache_key] = leg
        return leg

    # -- search ---------------------------------------------------------

    def _dfs(self, node_key, depth, max_vias, path_keys, seen):
        """Depth-first, LIFO. Tries the direct leg to the goal first at
        every node, so attempt 1 is exactly the old behaviour: one
        interpolation, no intermediate pose. Then expands the cheapest
        detour first. `seen` on (node, depth) keeps this from re-exploring
        the same state under a different ordering."""
        state = (node_key, depth)
        if state in seen:
            return None
        seen.add(state)

        leg = self._leg_for(node_key, self.GOAL_KEY, True)
        if leg.ok:
            return [leg]
        if depth >= max_vias:
            return None

        for cand in self._ordered_candidates(node_key):
            if cand in path_keys:
                continue
            sub = self._leg_for(node_key, cand, False)
            if not sub.ok:
                continue
            path_keys.append(cand)
            rest = self._dfs(cand, depth + 1, max_vias, path_keys, seen)
            path_keys.pop()
            if rest is not None:
                return [sub] + rest
        return None

    # -- diagnostics ----------------------------------------------------

    def _worst_failure_text(self):
        """The failure that came closest to being safe. More useful than
        'no path': it says how much clearance headroom was missing and
        where, which is what tells the operator whether to re-position the
        real arms somewhere roomier and run again."""
        failed = [leg for leg in self._leg_cache.values() if not leg.ok]
        if not failed:
            return "no leg was checked"
        coll = [leg for leg in failed if leg.fail_kind == "collision"]
        if coll:
            best = max(coll, key=lambda leg: (leg.min_clearance
                                              if leg.min_clearance is not None else -np.inf))
            return (f"closest safe-ish attempt: {best.label} -- {best.fail_reason} "
                    f"(needed {self.min_clearance:.4f}m)")
        return f"joint-limit failure only: {failed[-1].label} -- {failed[-1].fail_reason}"

    def _start_pose_note(self, start_q):
        """A start pose outside the model's limits is not a planning
        failure -- the real robot is wherever it is -- but it means no
        checked path can exist, so say so plainly rather than burning five
        attempts finding out."""
        bad = [(ALL_EXCITATION_JOINTS[i], start_q[i], self.lo[i], self.hi[i])
               for i in range(len(start_q))
               if start_q[i] < self.lo[i] - self.limit_tol
               or start_q[i] > self.hi[i] + self.limit_tol]
        if not bad:
            return None
        parts = ", ".join(f"{n}={q:+.4f} outside [{l:+.4f}, {h:+.4f}]"
                          for n, q, l, h in bad)
        return f"current pose is outside the model's joint limits: {parts}"

    # -- entry point ----------------------------------------------------

    def plan(self, start_q, goal_q=None, goal_vel=None, log=print,
             max_attempts=MAX_APPROACH_ATTEMPTS):
        """Find a checked path from start_q to the sequence's begin pose.
        Returns an ApproachPlan, or raises ApproachPlanningFailed with
        .diagnostics. Publishes nothing and moves nothing -- the caller
        decides whether to act on the result."""
        self._start_q = np.asarray(start_q, dtype=float).copy()
        over = np.maximum(self.lo - self._start_q, self._start_q - self.hi)
        snap = (over > 0) & (over <= APPROACH_START_SNAP_RAD)
        for i in np.flatnonzero(snap):
            clipped = float(np.clip(self._start_q[i], self.lo[i], self.hi[i]))
            log(f"  start pose: {ALL_EXCITATION_JOINTS[i]}={self._start_q[i]:+.6f} is "
                f"{over[i]:.2e} rad past its limit (end stop / encoder count) -- "
                f"planning from {clipped:+.6f}")
            self._start_q[i] = clipped
        self._goal_q = (self.sequence.pose_at(0.0) if goal_q is None
                        else np.asarray(goal_q, dtype=float))
        self._goal_vel = (self.sequence.velocity_at(0.0) if goal_vel is None
                          else np.asarray(goal_vel, dtype=float))
        if self._start_q.shape != self._goal_q.shape:
            raise RuntimeError(f"start pose has {self._start_q.size} joints, goal pose has "
                               f"{self._goal_q.size}")

        self._leg_cache.clear()
        self._checks = 0
        self._cache_hits = 0
        self._attempt_checks = 0

        diagnostics = []
        note = self._start_pose_note(self._start_q)
        if note:
            diagnostics.append(note)
            log(f"  NOTE: {note}")

        n_cands = len(self._via_candidates(self._start_q, self._goal_q))
        attempts_made = 0
        for attempt in range(1, max_attempts + 1):
            max_vias = attempt - 1
            if max_vias > n_cands:
                diagnostics.append(f"attempt {attempt}: no further intermediate poses to try "
                                   f"({n_cands} candidates exhausted)")
                break
            self._attempt_checks = 0
            attempts_made = attempt
            log(f"  approach attempt {attempt}/{max_attempts}: up to {max_vias} intermediate "
                f"pose(s), checking at {1.0 / self.sample_dt:.0f} Hz")
            seen = set()
            try:
                legs = self._dfs(self.START_KEY, 0, max_vias, [self.START_KEY], seen)
            except _BudgetExhausted as exc:
                if exc.scope == "total":
                    diagnostics.append(
                        f"attempt {attempt}: gave up after {self._checks} checked paths "
                        f"(total budget {APPROACH_TOTAL_CHECK_BUDGET})")
                    log(f"    check budget exhausted ({self._checks} paths) -- stopping search")
                    break
                legs = None
                diagnostics.append(
                    f"attempt {attempt} ({max_vias} intermediate pose(s)): gave up after "
                    f"{self._attempt_checks} checked paths without finding a safe route; "
                    f"{self._worst_failure_text()}")
                log(f"    {self._attempt_checks} paths checked, no safe route at this depth")
                continue

            if legs is not None:
                plan = ApproachPlan(legs, attempt, max_attempts, self._checks, self._cache_hits)
                log(f"  approach: safe path found on attempt {attempt}/{max_attempts} "
                    f"({plan.n_via} intermediate pose(s))")
                return plan

            diagnostics.append(f"attempt {attempt} ({max_vias} intermediate pose(s)): no safe "
                               f"route; {self._worst_failure_text()}")
            log(f"    no safe route at this depth; {self._worst_failure_text()}")

        raise ApproachPlanningFailed(
            f"no collision-free approach to the sequence begin pose found in "
            f"{attempts_made} attempt(s) (allowed {max_attempts}, "
            f"{n_cands} intermediate pose(s) available)",
            diagnostics=diagnostics)


class CalibrationRecorder(Node):
    def __init__(self, sequence_path, out_path):
        super().__init__("calibration_recorder")

        self.sequence = Sequence(sequence_path)
        self.get_logger().info(
            f"Loaded {sequence_path}: {len(self.sequence.segments)} segments, "
            f"{self.sequence.total_duration:.1f}s")

        self.model = mujoco.MjModel.from_xml_path(str(SCENE_PATH))
        self.data = mujoco.MjData(self.model)
        self.joint_qposadr = {
            name: self.model.jnt_qposadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)]
            for name in ALL_EXCITATION_JOINTS + [LIFT_JOINT]
        }

        # Live state from /joint_states -- position/velocity/effort per joint name.
        self.latest = {}  # name -> (pos, vel, eff)
        self.latest_stamp = None
        self.msg_count = 0
        self.msg_intervals = []
        self._last_msg_wall = None

        # Always exactly "what we last published" -- no assumed
        # interpolation shape, no clock-alignment bookkeeping. Updated
        # every publish tick (100Hz) in _stream_phase.
        self.commanded_positions = {}  # name -> target_pos

        self.halted = False
        self.halt_reason = None

        self._csv_file = None
        self._csv_writer = None
        self._csv_columns = None
        self._csv_header = None
        self.out_path = out_path

        # Per-segment ("episode") CSVs alongside the combined one, so a
        # segment can be analysed as soon as it finishes instead of after the
        # whole multi-hour run. Same columns as the combined CSV. Rows before
        # the main sequence go to 00_setup.csv; each main-sequence segment
        # gets its own file, closed the moment the next one starts. index.csv
        # gets one row per closed file, written as it closes.
        self.segments_dir = out_path.with_name(out_path.stem + "_segments")
        self._episode_key = None      # "setup" or a segment index
        self._episode_file = None
        self._episode_writer = None
        self._episode_meta = None     # dict for the index row
        self._index_file = None
        self._index_writer = None

        # Per-joint tracking-error samples accumulated since the last
        # periodic report; and the single worst error seen all run.
        self._error_accum = {}
        self._worst_overall = (None, 0.0)

        # Current-phase info for the GUI HUD, updated every tick by
        # _stream_phase. Read from the GUI thread; plain attribute
        # assignment is fine here (CPython GIL), no lock needed for a
        # display-only value like this.
        self.current_phase = "idle"
        self.phase_elapsed = 0.0
        self.phase_duration = 0.0
        self.phase_t0 = None  # time.monotonic() at the current phase's start

        self._gui_thread = None
        self._gui_stop = threading.Event()

        self.create_subscription(JointState, "/joint_states", self._joint_state_cb, 50)

        self.arm_l_pub = self.create_publisher(JointTrajectory, ARM_L_TOPIC, 10)
        self.arm_r_pub = self.create_publisher(JointTrajectory, ARM_R_TOPIC, 10)
        self.lift_pub = self.create_publisher(JointTrajectory, LIFT_TOPIC, 10)

        # Plans the move from wherever the arms actually are to the
        # sequence's begin pose, and collision-checks it before anything
        # is published. Owns its own MjData -- see the class docstring --
        # so it is safe against both the 50Hz safety timer (which uses
        # self.data) and the GUI thread.
        self.planner = ApproachPlanner(self.model, self.sequence)
        self.approach_plan = None  # set by plan_approach(); None means "not planned"

        self.create_timer(SAFETY_TICK_S, self._safety_tick)
        self.create_timer(REPORT_PERIOD_S, self._report_tick)

    # ---------------------------------------------------------------- I/O
    def _joint_state_cb(self, msg: JointState):
        now = time.monotonic()
        if self._last_msg_wall is not None:
            self.msg_intervals.append(now - self._last_msg_wall)
        self._last_msg_wall = now
        self.msg_count += 1

        for i, name in enumerate(msg.name):
            pos = msg.position[i] if i < len(msg.position) else float("nan")
            vel = msg.velocity[i] if i < len(msg.velocity) else float("nan")
            eff = msg.effort[i] if i < len(msg.effort) else float("nan")
            self.latest[name] = (pos, vel, eff)
        self.latest_stamp = msg.header.stamp

        # Record EVERY joint in the message, not just the 14 excitation
        # joints. CSV columns are fixed from the first message's joint
        # order; if a later message's joint set differs, log and skip it
        # rather than crash a multi-minute recording over one bad frame.
        if self._csv_writer is None:
            self._csv_columns = list(msg.name)
            self._csv_file = open(self.out_path, "w", newline="")
            header = ["t_sec"]
            for n in self._csv_columns:
                header += [f"{n}_pos", f"{n}_vel", f"{n}_eff"]
            self._csv_header = header
            self._csv_writer = csv.writer(self._csv_file)
            self._csv_writer.writerow(header)
            self.get_logger().info(f"Recording {len(self._csv_columns)} joints to {self.out_path}")
            self.segments_dir.mkdir(parents=True, exist_ok=True)
            self._index_file = open(self.segments_dir / "index.csv", "w", newline="")
            self._index_writer = csv.writer(self._index_file)
            self._index_writer.writerow(
                ["file", "type", "seed", "seq_t_start", "seq_t_end", "t_sec_first",
                 "t_sec_last", "n_samples", "status"])
            self._index_file.flush()
            self.get_logger().info(f"Per-segment CSVs go to {self.segments_dir}/")

        if list(msg.name) != self._csv_columns:
            self.get_logger().warn("joint_states name list changed mid-run -- skipping this sample")
            return

        row = [msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9]
        for i in range(len(msg.name)):
            row.append(msg.position[i] if i < len(msg.position) else "")
            row.append(msg.velocity[i] if i < len(msg.velocity) else "")
            row.append(msg.effort[i] if i < len(msg.effort) else "")
        self._csv_writer.writerow(row)
        self._write_episode_row(row)

    # Callbacks run inside _stream_phase's spin_once, i.e. on the same thread
    # that sets current_phase / phase_t0, so reading them here is consistent.
    def _current_episode_key(self):
        if self.current_phase == "main sequence" and self.phase_t0 is not None:
            return self.sequence.segment_index_at(time.monotonic() - self.phase_t0)
        if isinstance(self._episode_key, int):
            # After the main sequence ends, trailing samples stay with the
            # last segment rather than reopening a new file.
            return self._episode_key
        return "setup"

    def _write_episode_row(self, row):
        key = self._current_episode_key()
        if key != self._episode_key:
            self._close_episode("complete")
            self._open_episode(key, row[0])
        self._episode_writer.writerow(row)
        self._episode_meta["t_sec_last"] = row[0]
        self._episode_meta["n_samples"] += 1

    def _open_episode(self, key, t_first):
        if key == "setup":
            stem, seg_type, seed, t_start, t_end = "00_setup", "setup", "", "", ""
        else:
            seg = self.sequence.segments[key]
            stem = self.sequence.segment_file_stem(key)
            seg_type, seed = seg["type"], seg.get("seed", "")
            t_start, t_end = self.sequence._bounds[key]
        path = self.segments_dir / f"{stem}.csv"
        self._episode_file = open(path, "w", newline="")
        self._episode_writer = csv.writer(self._episode_file)
        self._episode_writer.writerow(self._csv_header)
        self._episode_key = key
        self._episode_meta = {"file": path.name, "type": seg_type, "seed": seed,
                              "seq_t_start": t_start, "seq_t_end": t_end,
                              "t_sec_first": t_first, "t_sec_last": t_first, "n_samples": 0}

    def _close_episode(self, status):
        if self._episode_file is None:
            return
        self._episode_file.close()
        m = self._episode_meta
        self._index_writer.writerow(
            [m["file"], m["type"], m["seed"], m["seq_t_start"], m["seq_t_end"],
             f"{m['t_sec_first']:.6f}", f"{m['t_sec_last']:.6f}", m["n_samples"], status])
        self._index_file.flush()
        self._csv_file.flush()
        self.get_logger().info(f"Segment file closed ({status}): {m['file']}, {m['n_samples']} samples")
        self._episode_file = None
        self._episode_writer = None

    def close(self):
        # A run that stopped early (halt, Ctrl-C) leaves its last segment
        # cut short -- mark it so nobody analyses it as a full segment.
        finished = (isinstance(self._episode_key, int)
                    and self._episode_key == len(self.sequence.segments) - 1
                    and self.current_phase == "main sequence"
                    and self.phase_elapsed >= self.phase_duration
                    and not self.halted)
        self._close_episode("complete" if finished else "partial")
        if self._index_file is not None:
            self._index_file.close()
        if self._csv_file is not None:
            self._csv_file.close()
        if self.msg_intervals:
            avg_hz = 1.0 / (sum(self.msg_intervals) / len(self.msg_intervals))
            self.get_logger().info(
                f"/joint_states: {self.msg_count} messages, average {avg_hz:.1f} Hz")
            if avg_hz < 99.0:
                self.get_logger().warn(
                    f"Average rate {avg_hz:.1f} Hz is below the 99 Hz target")
        if self._worst_overall[0] is not None:
            self.get_logger().info(
                f"Worst tracking error over the whole run: {self._worst_overall[0]} "
                f"= {self._worst_overall[1]:.4f} rad")
        self.stop_gui()

    # -------------------------------------------------------------- GUI
    # Runs in a background thread so the precise 100Hz control loop in
    # _stream_phase is never delayed by rendering. mujoco.viewer's own
    # rendering happens on its own native thread regardless -- this
    # thread's job is just to periodically update a separate mjData with
    # the latest real/commanded joint positions and call viewer.sync().
    # Reads self.latest / self.commanded_positions / self.current_phase
    # etc. directly (same process, no topics needed) -- plain attribute
    # reads are fine here (CPython GIL); this is a display value, not a
    # safety-critical one, so no lock.
    def start_gui(self):
        self._gui_thread = threading.Thread(target=self._gui_loop, daemon=True)
        self._gui_thread.start()

    def stop_gui(self):
        self._gui_stop.set()
        if self._gui_thread is not None:
            self._gui_thread.join(timeout=2.0)
            self._gui_thread = None

    def _gui_loop(self):
        data_real = mujoco.MjData(self.model)   # rendered
        data_cmd = mujoco.MjData(self.model)    # FK-only, for commanded joint positions
        joint_ids = {n: mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n)
                     for n in ALL_EXCITATION_JOINTS + [LIFT_JOINT]}

        try:
            with mujoco.viewer.launch_passive(self.model, data_real) as viewer:
                while viewer.is_running() and not self._gui_stop.is_set():
                    for name, adr in self.joint_qposadr.items():
                        if name in self.latest:
                            data_real.qpos[adr] = self.latest[name][0]
                    mujoco.mj_forward(self.model, data_real)

                    for name, adr in self.joint_qposadr.items():
                        if name in self.commanded_positions:
                            data_cmd.qpos[adr] = self.commanded_positions[name]
                        elif name in self.latest:
                            data_cmd.qpos[adr] = self.latest[name][0]
                    mujoco.mj_kinematics(self.model, data_cmd)

                    scn = viewer.user_scn
                    scn.ngeom = 0
                    identity_mat = np.eye(3).flatten()
                    for name, jid in joint_ids.items():
                        if name not in self.commanded_positions or name not in self.latest:
                            continue
                        p_real = data_real.xanchor[jid].copy()
                        p_cmd = data_cmd.xanchor[jid].copy()
                        err = float(np.linalg.norm(p_cmd - p_real))

                        if scn.ngeom < scn.maxgeom:
                            mujoco.mjv_initGeom(
                                scn.geoms[scn.ngeom], type=mujoco.mjtGeom.mjGEOM_SPHERE,
                                size=np.array([GUI_MARKER_RADIUS, 0, 0]), pos=p_cmd,
                                mat=identity_mat,
                                rgba=np.array([0.1, 0.6, 1.0, 0.9], dtype=np.float32))
                            scn.ngeom += 1

                        if err > GUI_VEC_MIN_ERR and scn.ngeom < scn.maxgeom:
                            t = float(np.clip(err / GUI_VEC_ERR_SATURATE, 0.0, 1.0))
                            width = GUI_VEC_WIDTH_MIN + (GUI_VEC_WIDTH_MAX - GUI_VEC_WIDTH_MIN) * t
                            g = scn.geoms[scn.ngeom]
                            mujoco.mjv_initGeom(
                                g, type=mujoco.mjtGeom.mjGEOM_ARROW, size=np.zeros(3),
                                pos=np.zeros(3), mat=identity_mat,
                                rgba=np.array([1.0, 1.0 - t, 0.0, 1.0], dtype=np.float32))
                            mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_ARROW, width, p_real, p_cmd)
                            scn.ngeom += 1

                    self._update_hud(viewer)
                    viewer.sync()
                    time.sleep(1.0 / GUI_RENDER_HZ)
        except Exception as e:
            self.get_logger().info(f"GUI thread stopping ({type(e).__name__})")

    def _update_hud(self, viewer):
        phase = self.current_phase
        elapsed = self.phase_elapsed
        duration = self.phase_duration
        pct = 100.0 * elapsed / duration if duration > 0 else 0.0
        eta_s = max(0.0, duration - elapsed)

        seg_label = ""
        if phase == "main sequence":
            seg_label = self.sequence.segment_info_at(elapsed)

        if self._error_accum:
            all_errs = [e for lst in self._error_accum.values() for e in lst]
            avg_err = sum(all_errs) / len(all_errs) if all_errs else 0.0
        else:
            avg_err = 0.0
        worst_name, worst_err = self._worst_overall

        text1 = (
            f"Phase: {phase}\n"
            f"{seg_label}\n"
            f"Progress: {pct:.1f}%  ETA: {eta_s:.1f}s\n"
            f"Tracking avg: {avg_err:.4f} rad\n"
            f"Worst ever: {worst_name} {worst_err:.4f} rad"
        )
        try:
            viewer.set_texts([(mujoco.mjtFontScale.mjFONTSCALE_150,
                                mujoco.mjtGridPos.mjGRID_TOPLEFT, text1, "")])
        except Exception:
            pass  # HUD is best-effort; never let a text-overlay hiccup kill the GUI thread

    # ------------------------------------------------------------ safety
    def _safety_tick(self):
        if self.halted:
            return

        # Watchdog: /joint_states must keep arriving.
        if self._last_msg_wall is not None:
            stale_for = time.monotonic() - self._last_msg_wall
            if stale_for > WATCHDOG_TIMEOUT_S:
                self._trigger_halt(
                    f"watchdog: /joint_states stale for {stale_for:.2f}s > {WATCHDOG_TIMEOUT_S}s")
                return

        if not self.latest:
            return

        # 1. Live self-collision distance, using the ACTUAL subscribed
        # pose (not commanded), same clearance rule as
        # excitation_trajectory_search's kMinClearanceM.
        for name, adr in self.joint_qposadr.items():
            if name in self.latest:
                self.data.qpos[adr] = self.latest[name][0]
        mujoco.mj_forward(self.model, self.data)
        for i in range(self.data.ncon):
            if self.data.contact[i].dist < CLEARANCE_MIN_M:
                self._trigger_halt(
                    f"self-collision: dist={self.data.contact[i].dist:.4f}m < {CLEARANCE_MIN_M}m")
                return

        # 2. Commanded vs. actually-subscribed tracking error.
        # self.commanded_positions is always exactly what was last
        # published -- no assumption about controller-internal
        # interpolation, no elapsed-time extrapolation.
        if self.commanded_positions:
            worst_name, worst_err = None, 0.0
            for name, target_pos in self.commanded_positions.items():
                if name not in self.latest:
                    continue
                err = abs(self.latest[name][0] - target_pos)
                self._error_accum.setdefault(name, []).append(err)
                if err > worst_err:
                    worst_err, worst_name = err, name
                if err > self._worst_overall[1]:
                    self._worst_overall = (name, err)
            if worst_name is not None and worst_err > TRACKING_ERROR_RAD:
                self._trigger_halt(
                    f"tracking error on {worst_name}: err={worst_err:.4f} rad > {TRACKING_ERROR_RAD} rad")

    def _report_tick(self):
        # Keep the combined CSV readable up to the last second while the run
        # is still going; the per-segment files flush when each one closes.
        if self._csv_file is not None:
            self._csv_file.flush()
        if not self._error_accum:
            return
        all_errs = [e for lst in self._error_accum.values() for e in lst]
        if not all_errs:
            return
        avg = sum(all_errs) / len(all_errs)
        worst_joint, worst_val = max(
            ((name, max(lst)) for name, lst in self._error_accum.items()),
            key=lambda kv: kv[1])
        self.get_logger().info(
            f"[tracking] avg={avg:.4f} rad  worst={worst_joint} {worst_val:.4f} rad "
            f"(n={len(all_errs)} samples/joint)")
        self._error_accum.clear()

    def _trigger_halt(self, reason):
        self.halted = True
        self.halt_reason = reason
        self.get_logger().error(f"HALT: {reason}")
        # No goal to cancel: stopping publication is the halt. Each
        # message's PUBLISH_LOOKAHEAD_S look-ahead is tiny (20ms), so the
        # controller coasts to a stop almost immediately and then holds.

    # ------------------------------------------------------- publishing
    def _publish_targets(self, target: dict):
        for pub, names in [(self.arm_l_pub, ARM_L_JOINTS),
                            (self.arm_r_pub, ARM_R_JOINTS),
                            (self.lift_pub, [LIFT_JOINT])]:
            present = [n for n in names if n in target]
            if not present:
                continue
            traj = JointTrajectory()
            traj.joint_names = present
            pt = JointTrajectoryPoint()
            pt.positions = [float(target[n]) for n in present]
            sec = int(PUBLISH_LOOKAHEAD_S)
            pt.time_from_start = DurationMsg(sec=sec, nanosec=int((PUBLISH_LOOKAHEAD_S - sec) * 1e9))
            traj.points = [pt]
            pub.publish(traj)

    def wait_for_subscribers(self, timeout_s=SUBSCRIBER_WAIT_TIMEOUT_S):
        t0 = time.monotonic()
        for pub, name in [(self.arm_l_pub, ARM_L_TOPIC),
                           (self.arm_r_pub, ARM_R_TOPIC),
                           (self.lift_pub, LIFT_TOPIC)]:
            while pub.get_subscription_count() == 0:
                if time.monotonic() - t0 > timeout_s:
                    raise RuntimeError(
                        f"no subscriber on {name} after {timeout_s}s -- is the controller running?")
                rclpy.spin_once(self, timeout_sec=0.1)
            self.get_logger().info(f"  {name}: subscriber connected")

    # -------------------------------------------------------- streaming
    def _stream_phase(self, duration, position_fn, phase_name):
        """position_fn(elapsed_s) -> {joint_name: target_pos}. Publishes
        one single-point trajectory message per active controller every
        CONTROL_DT until duration elapses or a halt is triggered.
        Continuous -- no chunk boundaries, no goal handoffs."""
        if self.halted:
            raise HaltRequested(self.halt_reason)

        # Nothing spins between phases or while plan_approach()/start_gui()
        # run, so /joint_states can sit unprocessed for longer than the
        # watchdog allows -- and the first spin_once below may run the 50Hz
        # safety tick before draining that backlog, halting on data that is
        # only stale because we weren't listening. Drain it and wait for a
        # genuinely fresh message before the first command of this phase.
        # Clearing _last_msg_wall pauses only the watchdog (the safety tick
        # skips it while None); the next /joint_states callback sets it again.
        self._last_msg_wall = None
        deadline = time.monotonic() + WATCHDOG_TIMEOUT_S
        while self._last_msg_wall is None:
            if time.monotonic() > deadline:
                self._trigger_halt(f"no fresh /joint_states within {WATCHDOG_TIMEOUT_S}s "
                                   f"before starting {phase_name}")
                raise HaltRequested(self.halt_reason)
            rclpy.spin_once(self, timeout_sec=CONTROL_DT)
        # The first callback may still be a queued old sample; keep spinning
        # briefly without blocking so the rest of the backlog (subscription
        # depth 50 = 0.5s at 100Hz) is processed and self.latest is current.
        drain_until = time.monotonic() + 0.1
        while time.monotonic() < drain_until:
            rclpy.spin_once(self, timeout_sec=0.0)
        if self.halted:
            raise HaltRequested(self.halt_reason)

        t0 = time.monotonic()
        self.current_phase = phase_name
        self.phase_duration = duration
        self.phase_elapsed = 0.0
        self.phase_t0 = t0
        next_tick = t0
        last_pct = -1
        while True:
            now = time.monotonic()
            elapsed = now - t0
            if elapsed >= duration:
                break
            if self.halted:
                raise HaltRequested(self.halt_reason)

            target = position_fn(elapsed)
            self._publish_targets(target)
            self.commanded_positions = target
            self.phase_elapsed = elapsed

            pct = int(100 * elapsed / duration)
            if pct != last_pct and pct % 20 == 0:
                self.get_logger().info(f"  {phase_name}: {pct}% (t={elapsed:.1f}/{duration:.1f}s)")
                last_pct = pct

            next_tick += CONTROL_DT
            rclpy.spin_once(self, timeout_sec=max(0.0, next_tick - time.monotonic()))

        if self.halted:
            raise HaltRequested(self.halt_reason)
        # Publish the exact final target once more to settle precisely.
        target = position_fn(duration)
        self._publish_targets(target)
        self.commanded_positions = target
        self.phase_elapsed = duration
        self.get_logger().info(f"  {phase_name}: complete")

    # ------------------------------------------------------------ phases
    def plan_approach(self, allow_unverified=False):
        """Decide how to get from the arms' current real pose to the
        sequence's begin pose, and collision-check the whole path, BEFORE
        anything is commanded. Nothing here publishes.

        start_q is read fresh from /joint_states -- the planning result is
        only valid for the pose the arms are actually in, which is why this
        has to run after wait_for_subscribers() and not at construction.

        On success self.approach_plan is set and move_arms_to_begin_pose()
        streams it. On failure every diagnostic line is logged and
        ApproachPlanningFailed propagates; plan_approach is called before
        move_lift_to_preset() precisely so that a failure aborts while the
        robot is still exactly where it started -- the failsafe the user
        asked for is "don't move at all", not "stop halfway".
        """
        if allow_unverified:
            self.get_logger().warn(
                "--allow-unverified-approach is set: the move to the begin pose will be a "
                "straight joint-space interpolation with NO collision check. Nothing has "
                "verified that this path is clear.")
            self.approach_plan = None
            return

        missing = [n for n in ALL_EXCITATION_JOINTS if n not in self.latest]
        if missing:
            raise RuntimeError(f"no /joint_states data yet for {missing} -- cannot plan")
        start_q = np.array([self.latest[n][0] for n in ALL_EXCITATION_JOINTS])

        goal_q = self.sequence.pose_at(0.0)
        max_disp = float(np.max(np.abs(goal_q - start_q)))
        self.get_logger().info(
            f"Planning the move to the sequence's begin pose: "
            f"{max_disp:.3f} rad max joint displacement, "
            f"{CLEARANCE_MIN_M:.2f}m clearance threshold, "
            f"up to {MAX_APPROACH_ATTEMPTS} attempt(s)")
        if max_disp > 0.5:
            self.get_logger().warn(
                f"the real arms are {max_disp:.3f} rad (max joint) away from the sequence's "
                f"begin pose -- that is a long move through unverified space; consider "
                f"pre-positioning them closer (play_trajectory_sequence.py --first-pose-only "
                f"shows the target pose)")

        try:
            plan = self.planner.plan(start_q, log=self.get_logger().info)
        except ApproachPlanningFailed as exc:
            self.get_logger().error("=" * 72)
            self.get_logger().error("APPROACH PLANNING FAILED -- FAILSAFE ENGAGED")
            for line in exc.diagnostics:
                for sub in str(line).splitlines():
                    self.get_logger().error(f"  {sub}")
            self.get_logger().error(
                f"No collision-free path from the arms' current pose to the sequence's begin "
                f"pose was found within {MAX_APPROACH_ATTEMPTS} attempt(s). The arms are NOT "
                f"moving and no command has been published. Move the real arms somewhere "
                f"further from the table/each other (in particular, away from any pair of "
                f"links named above) and run again.")
            self.get_logger().error("=" * 72)
            raise

        for line in plan.describe().splitlines():
            self.get_logger().info(line)
        self.approach_plan = plan

    def move_lift_to_preset(self):
        if LIFT_JOINT not in self.latest:
            raise RuntimeError("no /joint_states data for lift_joint yet")
        current = self.latest[LIFT_JOINT][0]
        distance = abs(LIFT_PRESET - current)
        duration = max(MIN_MOVE_DURATION_S, distance / LIFT_MAX_VEL)
        self.get_logger().info(
            f"Moving lift_joint {current:.4f} -> {LIFT_PRESET:.4f} over {duration:.1f}s")

        def position_fn(elapsed):
            s = quintic_s(elapsed / duration)
            return {LIFT_JOINT: current + s * (LIFT_PRESET - current)}

        self._stream_phase(duration, position_fn, "lift move")

    def move_arms_to_begin_pose(self):
        """Follow the collision-checked plan from plan_approach(), or fall
        back to the old unchecked interpolation when planning was disabled.

        plan_approach() has already run (and already refused to continue if
        it found nothing), so this is purely execution: every leg it streams
        was verified at the streaming rate by ApproachPlanner before any
        command was sent.
        """
        if self.approach_plan is None:
            self.get_logger().warn(
                "no verified approach plan available -- falling back to the unchecked "
                "joint-space interpolation")
            return self._move_arms_naive()

        plan = self.approach_plan
        self.get_logger().info(
            f"Following the verified approach: {len(plan.legs)} leg(s), {plan.n_via} "
            f"intermediate pose(s), {plan.total_duration:.1f}s of motion, worst checked "
            f"clearance {fmt_clearance(plan.min_clearance)}")
        for idx, leg in enumerate(plan.legs, 1):
            if idx > 1:
                # leg.label reads "FROM  ->  TO"; a leg after the first starts
                # where the previous one ended, so its FROM is the via pose we
                # have just come to rest on.
                via = leg.label.split("  ->  ")[0]
                self.get_logger().info(f"  reached intermediate pose: {via}")
            if not leg.ok:
                # Defensive: plan() only ever hands back verified legs.
                raise RuntimeError(f"refusing to stream unverified leg: {leg.label}")

            def position_fn(elapsed, leg=leg):
                q = leg.position_at(elapsed)
                return {n: float(q[j]) for j, n in enumerate(ALL_EXCITATION_JOINTS)}

            self._stream_phase(leg.duration, position_fn, f"approach leg {idx}/{len(plan.legs)}")

        self.get_logger().info("  arms are at the sequence's begin pose")

    def _move_arms_naive(self):
        """The original Stage 3, kept verbatim.

        A straight joint-space interpolation from wherever the arms are to
        the sequence's begin pose, with nothing checking that the 14 joints
        moving independently miss each other, the body, or the table. Used
        only when --allow-unverified-approach was passed, or when no plan
        exists at all.
        """
        begin_pose = self.sequence.pose_at(0.0)      # 14 values, ARM_L + ARM_R order
        begin_vel = self.sequence.velocity_at(0.0)   # what the main sequence will demand at t=0
        begin_l, begin_l_vel = begin_pose[:7], begin_vel[:7]
        begin_r, begin_r_vel = begin_pose[7:], begin_vel[7:]

        current_l = np.array([self.latest[n][0] for n in ARM_L_JOINTS])
        current_r = np.array([self.latest[n][0] for n in ARM_R_JOINTS])

        max_disp = max(np.max(np.abs(begin_l - current_l)), np.max(np.abs(begin_r - current_r)))
        duration = max(MIN_MOVE_DURATION_S, max_disp / ARM_INTERP_MAX_VEL)
        self.get_logger().info(f"Interpolating both arms to the sequence's begin pose over "
                                f"{duration:.1f}s (max joint displacement {max_disp:.3f} rad, "
                                f"ending at the main sequence's own starting velocity, not zero)")

        def position_fn(elapsed):
            out = {}
            for i, n in enumerate(ARM_L_JOINTS):
                out[n] = quintic_blend_matched(current_l[i], 0.0, begin_l[i], begin_l_vel[i],
                                                elapsed, duration)
            for i, n in enumerate(ARM_R_JOINTS):
                out[n] = quintic_blend_matched(current_r[i], 0.0, begin_r[i], begin_r_vel[i],
                                                elapsed, duration)
            return out

        self._stream_phase(duration, position_fn, "arm interpolation to begin pose")

    def play_main_sequence(self):
        total = self.sequence.total_duration
        self.get_logger().info(
            f"Streaming main sequence: {total:.1f}s, continuous {int(1/CONTROL_DT)}Hz position stream "
            "(no chunking)")

        def position_fn(elapsed):
            pose = self.sequence.pose_at(elapsed)
            out = {}
            for i, n in enumerate(ARM_L_JOINTS):
                out[n] = pose[i]
            for i, n in enumerate(ARM_R_JOINTS):
                out[n] = pose[7 + i]
            return out

        self._stream_phase(total, position_fn, "main sequence")


def ros_isolation_banner():
    """One line describing the ROS network isolation this process runs under.

    Logged at startup because hardware_mode:=false in a launch file does NOT
    isolate this process from a real robot -- only ROS_DOMAIN_ID and
    ROS_LOCALHOST_ONLY do. An unset ROS_DOMAIN_ID means domain 0, which is
    also what a real robot's bringup typically uses.
    """
    domain = os.environ.get("ROS_DOMAIN_ID", "<unset -> 0>")
    localhost = os.environ.get("ROS_LOCALHOST_ONLY", "<unset -> 0>")
    note = ""
    if localhost in ("<unset -> 0>", "0", ""):
        note = ("  (ROS_LOCALHOST_ONLY is off -- this node can see, and be seen by, "
                "anything else on this domain)")
    return f"ROS isolation: ROS_DOMAIN_ID={domain}  ROS_LOCALHOST_ONLY={localhost}{note}"


def parse_pose_string(text):
    """--from-pose "q1,...,q14" -> (14,) float array of radians, in
    ARM_L_JOINTS then ARM_R_JOINTS order -- the same order used everywhere
    else in this file and in trajectory_sequence.json."""
    try:
        values = [float(p) for p in text.replace(",", " ").split()]
    except ValueError as exc:
        raise SystemExit(f"--from-pose: not every value parsed as a number ({exc})")
    n = len(ALL_EXCITATION_JOINTS)
    if len(values) != n:
        raise SystemExit(f"--from-pose: expected exactly {n} values, "
                         f"{ALL_EXCITATION_JOINTS[0]} .. {ALL_EXCITATION_JOINTS[-1]} "
                         f"in that order, got {len(values)}")
    return np.array(values)


def read_current_arm_pose(timeout_s=5.0, with_lift=False):
    """Read the arms' real pose from /joint_states, read-only.

    The probe node subscribes and creates NO publisher, so it cannot command
    the robot even by accident -- which is the whole point of --plan-only.

    with_lift=True also waits for lift_joint and returns (arm_q, lift_pos),
    which --preview needs to show the real run's lift move.
    """
    needed = ALL_EXCITATION_JOINTS + ([LIFT_JOINT] if with_lift else [])
    node = None
    try:
        rclpy.init()
        holder = {}
        node = rclpy.create_node("approach_plan_probe")
        node.create_subscription(
            JointState, "/joint_states",
            lambda msg: holder.update(dict(zip(msg.name, msg.position))), 50)
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if all(n in holder for n in needed):
                break
        missing = [n for n in needed if n not in holder]
        if missing:
            raise SystemExit(f"--from-joint-states: no /joint_states for {missing} "
                             f"within {timeout_s:.1f}s")
        arm_q = np.array([holder[n] for n in ALL_EXCITATION_JOINTS])
        return (arm_q, float(holder[LIFT_JOINT])) if with_lift else arm_q
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def plan_only_main(args):
    """--plan-only: run the planner and report, with no publisher of our own
    and no motion. Returns a process exit code."""
    print(ros_isolation_banner())
    model = mujoco.MjModel.from_xml_path(str(SCENE_PATH))
    sequence = Sequence(args.sequence)
    print(f"Sequence {args.sequence}: {len(sequence.segments)} segments, "
          f"{sequence.total_duration:.1f}s")

    start_lift = LIFT_PRESET
    if args.from_pose is not None:
        start_q = parse_pose_string(args.from_pose)
        print("Start pose: from --from-pose")
    else:
        print("Start pose: from /joint_states (read-only -- no publishers are created)")
        if args.preview:
            start_q, start_lift = read_current_arm_pose(with_lift=True)
            print(f"  read {len(ALL_EXCITATION_JOINTS)} arm joints + {LIFT_JOINT} "
                  f"({start_lift:+.4f})")
        else:
            start_q = read_current_arm_pose()
            print(f"  read {len(ALL_EXCITATION_JOINTS)} joints")

    goal_q = sequence.pose_at(0.0)
    print("")
    print(f"  {'joint':>14s} {'start':>10s} {'begin':>10s} {'delta':>10s}")
    for i, n in enumerate(ALL_EXCITATION_JOINTS):
        print(f"  {n:>14s} {start_q[i]:+10.4f} {goal_q[i]:+10.4f} "
              f"{goal_q[i] - start_q[i]:+10.4f}")
    max_disp = float(np.max(np.abs(goal_q - start_q)))
    print(f"  (radians; max per-joint displacement {max_disp:.4f} rad)")
    print("")
    print(f"A direct interpolation would take "
          f"{max(MIN_MOVE_DURATION_S, max_disp / ARM_INTERP_MAX_VEL):.1f}s "
          f"at ARM_INTERP_MAX_VEL={ARM_INTERP_MAX_VEL} rad/s")

    print("")
    planner = ApproachPlanner(model, sequence)
    try:
        plan = planner.plan(start_q, log=print)
    except ApproachPlanningFailed as exc:
        print("")
        print("=" * 72)
        print("APPROACH PLANNING FAILED -- FAILSAFE")
        print("A real run from this start pose would not move at all.")
        print("=" * 72)
        for line in exc.diagnostics:
            print(str(line))
        print("=" * 72)
        return 1

    print("")
    print(plan.describe())
    print("")
    print("OK: this path is clear. A real run from this start pose would move as "
          "described above and then start the sequence.")
    if args.preview:
        preview_plan(model, sequence, plan, start_q, start_lift, args.speed)
    return 0


def preview_plan(model, sequence, plan, start_q, start_lift, speed):
    """--preview: play in the MuJoCo viewer exactly what a real run from this
    start pose would stream -- lift move, every approach leg, then the main
    sequence -- using the same position functions the real run publishes
    from. Sim only: mj_forward on a local MjData, no ROS, no publishers."""
    import mujoco.viewer
    from play_trajectory_sequence import update_contact_markers

    data = mujoco.MjData(model)
    adr = {n: model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)]
           for n in ALL_EXCITATION_JOINTS + [LIFT_JOINT]}

    # (label, duration, fn(t) -> (arm_q, lift)) in the order the real run
    # executes them: move_lift_to_preset, move_arms_to_begin_pose,
    # play_main_sequence.
    lift_dur = max(MIN_MOVE_DURATION_S, abs(LIFT_PRESET - start_lift) / LIFT_MAX_VEL)
    phases = [("lift move", lift_dur,
               lambda t: (start_q, start_lift + quintic_s(t / lift_dur) * (LIFT_PRESET - start_lift)))]
    for i, leg in enumerate(plan.legs, 1):
        phases.append((f"approach leg {i}/{len(plan.legs)}", leg.duration,
                       lambda t, leg=leg: (leg.position_at(t), LIFT_PRESET)))
    phases.append(("main sequence", sequence.total_duration,
                   lambda t: (sequence.pose_at(t), LIFT_PRESET)))
    total = sum(d for _, d, _ in phases)

    print("")
    print(f"PREVIEW at {speed}x (sim only, nothing is published): "
          + ", ".join(f"{name} {d:.1f}s" for name, d, _ in phases))
    print(f"  {total:.1f}s of run time -> {total / speed / 60:.1f} min on screen. "
          f"Close the viewer window to stop.")

    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] = False
        viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTFORCE] = False
        t0 = time.time()
        last_label = None
        while viewer.is_running():
            t_run = (time.time() - t0) * speed
            if t_run >= total:
                print("  preview reached the end of the run")
                break
            t_phase = t_run
            for label, dur, fn in phases:
                if t_phase < dur:
                    break
                t_phase -= dur
            arm_q, lift = fn(t_phase)
            for j, n in enumerate(ALL_EXCITATION_JOINTS):
                data.qpos[adr[n]] = arm_q[j]
            data.qpos[adr[LIFT_JOINT]] = lift
            mujoco.mj_forward(model, data)
            update_contact_markers(viewer, data)

            seg = f"\n{sequence.segment_info_at(t_phase)}" if label == "main sequence" else ""
            if label != last_label:
                print(f"  t={t_run:7.1f}s  {label}")
                last_label = label
            try:
                viewer.set_texts([(mujoco.mjtFontScale.mjFONTSCALE_150,
                                   mujoco.mjtGridPos.mjGRID_TOPLEFT,
                                   f"PREVIEW {speed}x (not published)\n{label}{seg}\n"
                                   f"run time {t_run:.0f}/{total:.0f}s", "")])
            except Exception:
                pass  # HUD is best-effort
            viewer.sync()
            time.sleep(1.0 / 60.0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sequence", type=Path, default=DEFAULT_SEQUENCE_PATH)
    parser.add_argument("--out", type=Path, default=SCRIPT_DIR / "recording.csv")
    parser.add_argument("--no-gui", action="store_true",
                         help="skip the live MuJoCo tracking GUI (headless operation)")
    parser.add_argument("--plan-only", action="store_true",
                         help="plan and collision-check the move to the sequence's begin "
                              "pose, print the verdict, and exit -- no ROS node of our "
                              "own, no publishers, no motion. Safe with the robot powered on.")
    parser.add_argument("--from-pose", default=None, metavar="q1,...,q14",
                         help="with --plan-only: the start pose to plan from, 14 comma- or "
                              "space-separated radians in arm_l_joint1..7, arm_r_joint1..7 "
                              "order (default: read the real arms from /joint_states)")
    parser.add_argument("--from-joint-states", action="store_true",
                         help="with --plan-only: read the start pose from /joint_states "
                              "using a read-only subscriber (no publishers are created)")
    parser.add_argument("--preview", action="store_true",
                         help="with --plan-only: after a successful plan, play the whole run "
                              "(lift move, approach legs, main sequence) in the MuJoCo viewer. "
                              "Sim only -- still no publishers, no motion")
    parser.add_argument("--speed", type=float, default=4.0,
                         help="with --preview: playback speed multiplier (default 4)")
    parser.add_argument("--allow-unverified-approach", action="store_true",
                         help="skip the collision check on the move to the begin pose and "
                              "use the pre-planner straight joint-space interpolation. "
                              "Reproduces the old behaviour exactly; not meant for a "
                              "powered robot.")
    args = parser.parse_args()

    if args.from_pose is not None and args.from_joint_states:
        parser.error("--from-pose and --from-joint-states are mutually exclusive")
    if not args.plan_only and (args.from_pose is not None or args.from_joint_states
                               or args.preview):
        parser.error("--from-pose, --from-joint-states and --preview only apply to --plan-only")

    if args.plan_only:
        sys.exit(plan_only_main(args))

    rclpy.init()
    node = CalibrationRecorder(args.sequence, args.out)
    try:
        node.get_logger().info(ros_isolation_banner())
        node.get_logger().info("Waiting for /joint_states...")
        while not node.latest and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)

        node.get_logger().info("Waiting for controller subscribers...")
        node.wait_for_subscribers()

        # BEFORE the lift moves: plan_approach() reads the current real pose
        # and either produces a verified path or aborts (failsafe) while the
        # robot is still exactly where it started. The lift only moves once a
        # path exists, so a planning failure costs no motion at all.
        node.plan_approach(allow_unverified=args.allow_unverified_approach)

        if not args.no_gui:
            node.get_logger().info("Starting live tracking GUI...")
            node.start_gui()

        node.move_lift_to_preset()
        node.move_arms_to_begin_pose()
        node.play_main_sequence()
        node.get_logger().info("Sequence complete, no halts.")

    except ApproachPlanningFailed as exc:
        # plan_approach() has already logged the full diagnostics; nothing was
        # published, so there is no partial motion and nothing to keep.
        node.get_logger().error(f"Aborted before any motion: {exc}. "
                                f"No command was published.")
        sys.exit(2)
    except HaltRequested as e:
        node.get_logger().error(f"Recording stopped early: {e.reason}")
        node.get_logger().error(f"Partial recording kept at {args.out}")
        sys.exit(1)
    except KeyboardInterrupt:
        node.get_logger().warn("Interrupted by user")
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
