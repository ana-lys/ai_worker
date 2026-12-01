#!/usr/bin/env python3
"""Semi-automatic load-cell contact episodes (see ../contact_force_episode_plan.md).

The EE carries a 4 cm ball whose centre IS the IK gripper site (moved there in ffw_bg2.xml). It
presses a single-axis load cell fixed in marker_frame (ENU). The script records
static force levels together with joint position / velocity / effort, for
gravity + J^T F verification.

Modes
  monitor    passive. Live forces, marker TF and ball-centre (TCP) pose in
             base_link and marker_frame, plus FK-vs-TF/solver sanity checks.
  calibrate  passive. Tare, then the operator jogs the ball into the pad with
             the SpaceMouse. The script detects the contact, fits the contact
             point, and stores it in marker_frame (config/loadcell_rig_contacts.json).
  episode    COMMANDS THE ROBOT (needs --allow-motion). Rebuilds start/contact
             from the stored marker-frame contact, checks orientations with
             /ik_shadow/solve_ee_pose, then runs tare -> approach -> load staircase
             (--unload-steps: a back-off hold after every level) -> retract,
             repeated --reps times. A per-joint overload budget (HEAT_*) stops the
             loading before the servo protection trips.

The passive modes create no publishers at all. episode drives the arm through
the solver's absolute-pose input /quest/<arm>/ee_target_pose. While it runs it
keeps joy_hand silent via /spacemouse/<arm>/external_hold (1 s watchdog in
joy_hand).

  source /opt/ros/jazzy/setup.bash && source ~/robotis_ws/install/setup.bash
  .venv/bin/python contact_force_episodes.py monitor
  .venv/bin/python contact_force_episodes.py calibrate --arm right --dir -X
  .venv/bin/python contact_force_episodes.py episode --arm right --dir -X --allow-motion
"""
import argparse
import collections
import csv
import json
import math
import os
import random
import re
import select
import signal
import subprocess
import sys
import termios
import threading
import time
import tty
from datetime import datetime
from pathlib import Path

import mujoco
import numpy as np
import rclpy
import tf2_ros
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from scipy.spatial.transform import Rotation as Rot, Slerp
from geometry_msgs.msg import Pose, PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32MultiArray

SCRIPT_DIR = Path(__file__).resolve().parent
PKG_DIR = SCRIPT_DIR.parent
SCENE_PATH = PKG_DIR / "3rd_party" / "robotis_ffw" / "scene_inverse_kinematic.xml"
CONTACTS_FILE = PKG_DIR / "config" / "loadcell_rig_contacts.json"
RECORD_ROOT = SCRIPT_DIR / "recordings"

# ── Rig ────────────────────────────────────────────────────────────────
MARKER_FRAME = "marker_frame"
BASE_FRAME = "base_link"
FORCE_TOPIC = "/loadcell/force"          # Float32MultiArray [f0, f1], N, ~10.8 Hz
FORCE_FULL_SCALE_N = 98.1                # 10 kg cells
IGNORED_SENSORS = set()                  # --ignore-sensor: channels left out of every check (e.g. a removed cell)
# The IK model's *_gripper_site IS the ball centre (moved +0.045 m along its
# local x in ffw_bg2.xml, 2026-09-27), so no extra tool offset here.
BALL_OFFSET_SITE = np.array([0.0, 0.0, 0.0])
BALL_RADIUS = 0.020
# Push direction of the HAND in marker_frame -> the load cell it loads.
# Sensor 0 measures along marker X and sensor 1 along Z. Confirm the force
# sign at the first push; it is recorded per contact as `force_sign`.
DIRECTIONS = {
    "-X": (0, np.array([-1.0, 0.0, 0.0])),
    # Y: the probe detects which cell answers and stores it (entry "sensor")
    "+Y": (0, np.array([0.0, 1.0, 0.0])),
    "-Y": (0, np.array([0.0, -1.0, 0.0])),
    "+X": (0, np.array([1.0, 0.0, 0.0])),
    "-Z": (1, np.array([0.0, 0.0, -1.0])),
    "+Z": (1, np.array([0.0, 0.0, 1.0])),
}
ARMS = {
    "left": dict(site="left_gripper_site", link7="arm_l_link7",
                 joints=[f"arm_l_joint{i}" for i in range(1, 8)],
                 achieved="/ik_solver/achieved_ee_pose_l"),
    "right": dict(site="right_gripper_site", link7="arm_r_link7",
                  joints=[f"arm_r_joint{i}" for i in range(1, 8)],
                  achieved="/ik_solver/achieved_ee_pose_r"),
}

# ── Episode tuning ─────────────────────────────────────────────────────
TARE_S = 0.5                   # + at least TARE_MIN_SAMPLES force samples (stream has 0.35 s gaps)
TARE_MIN_SAMPLES, TARE_MAX_S = 5, 2.0
SETTLE_F_N, SETTLE_F_BAND_N, SETTLE_F_TIMEOUT_S = 3, 0.3, 3.0   # force must be steady before any zero
START_GAP_M = 0.020            # ball-centre start = contact centre - 20 mm (ball surface 20 mm off the pad)
CONTACT_MIN_N = 0.5            # contact threshold floor; the actual threshold is max(this, 5 sigma)
CONTACT_CONSEC = 3
F_STOP_N = 73.6                # 7.5 kg: loading ends once a level passes this, then straight back to the start
F_ABORT_N = 85.0
F_SAT_FRAC = 0.95
OFF_AXIS_ABORT_N = 15.0
FORCE_STALE_S = 0.6            # cell runs at ~10.8 Hz but its stream has 0.33 s gaps + bursts (measured)
JOINT_STALE_S = 0.5            # joint + force streams both hiccup ~0.35 s together at times
MARKER_STALE_S = 0.5
MARKER_SPREAD_M = 0.002
MARKER_SPREAD_RAD = math.radians(0.5)
MARKER_SPREAD_SCALE = 1.0      # --marker-spread-mm scales both limits (few visible tags -> noisier pose)
APPROACH_FAST = 0.010          # m/s, until 5 mm before the expected contact
APPROACH_SLOW = 0.002          # m/s, final approach (10 Hz force, 0.35 s gaps -> <=0.7 mm overshoot)
LOAD_STEP_SPEED = 0.004        # m/s, goal moves between staircase levels (steps 1-3 mm)
PLATEAU_DF_N = 1.0             # two levels in a row adding less than this -> arm at its limit, stop
SAT_K_FRAC = 0.5               # a level's stiffness below this x the press median -> arm saturating, stop
APPROACH_OVERRUN_M = 0.008     # no contact once the MEASURED ball is 8 mm past the expected contact -> abort
APPROACH_GOAL_EXTRA_M = 0.020  # the goal may lead the real ball by up to this much to get it there
APPROACH_BLOCKED_M = 0.015     # ...but goal more than this ahead with no force = blocked -> abort
PRESS_MAX_M = 0.040            # goal depth past contact; arm is ~2-4 N/mm (measured), 73.6 N needs ~25-35 mm
# The load cell flexes (~3 N/mm measured), so the contact point moves with the
# pad: contact = ball centre + BALL_RADIUS * push axis, tracked live. Only a
# slip is an error: force falling while the ball keeps going, or runaway travel.
BALL_TRAVEL_MAX_M = 0.035      # measured ball travel past first contact (73.6 N at ~3 N/mm is ~25 mm)
SLIP_DROP_FRAC = 0.3           # load phase: force below (1-this) x running max -> slip
SLIP_MIN_N = 5.0               # ...only once the running max exceeds this
LEVEL_DF_N = 12.0              # force per staircase level (~7 levels to 73.6 N at 4.5 N/mm)
K_START_N_PER_M = 3000.0       # stiffness guess sizing the first step (rig measured 3-6 N/mm)
K_PRIOR_N_PER_M = 6000.0       # stiffness floor for the overshoot cap (rig measured 2-6 N/mm)
STEP_MIN_M, STEP_MAX_M = 0.0001, 0.003
HOLD_S, STATIC_S = 1.2, 0.8
# Servo overload protection: current above the rated continuous value for "an extended
# time" trips it (Robotis e-manual, no duration published); a slow unload staircase did.
# Guard: per joint, heat = leaky integral of (I/I_ref)^2 - 1 while above I_ref. I_ref is
# the rated current for the YMs; J7 (PH42) is clipped by the driver's 1.5 A current limit
# (its rated current), so there the "persistent load at max output" is the risk and I_ref
# is 1.3 A. The 698 presses of 2026-09-27/28 that did NOT trip peaked at 13.4 (YM080,
# J1-J3), 11.6 (YM070, J4-J6) and 5.5 (J7). Loading stops at HEAT_SOFT, abort at 1.0.
EFF_TO_A = np.array([13 * 0.01] * 3 + [25 * 0.01] * 3 + [0.001])   # /joint_states effort -> A
I_RATED_A = np.array([10.7] * 3 + [11.0] * 3 + [1.3])
HEAT_SURVIVED = np.array([13.4] * 3 + [11.6] * 3 + [5.5])
HEAT_SOFT, HEAT_TAU_S = 0.6, 30.0
# --unload-steps: after each loading hold, back off and hold there (zig-zag), so the
# friction band is seen from both sides at every level without a long descent at high
# current. The back-off force keeps every joint's predicted current <= BACKOFF_I_FRAC of
# rated (linear from the contact current), and is at least one level down.
BACKOFF_I_FRAC = 0.9
BACKOFF_MIN_N = 5.0
BACKOFF_LEVEL0 = 100            # recorded level id of the back-off after load level k: 100 + k
RETRACT_SPEED = 0.040
MOVE_SPEED = 0.060             # free-space move to the start
REORIENT_RATE_DEG_S = 20.0     # orientation change on the way to / at the start
TARE_DRIFT_N = 1.0
CTRL_DT = 0.01
GOAL_MAX_STEP_M = 0.002        # per tick, mirrors the plan's joy_hand step limit
# Orientation search: rotations about the push axis x tilts about a perpendicular axis.
SEARCH_YAW_DEG = [0, 15, -15, 30, -30, 45, -45]
SEARCH_TILT_DEG = [0, 10, -10]
IK_POS_TOL, IK_ROT_TOL = 0.008, math.radians(2.0)   # solver residual alone is 5-7 mm at some poses
IK_MIN_CLEARANCE = 0.010       # --min-clearance-mm; the shoulder sits ~18-21 mm from its own mount at some poses
GOTO_POS_TOL = 0.008            # goto: the solver's residual alone is 2-5 mm, more after a long move
SEARCH_IK_ITERS = 200          # candidate checks: same verdicts as 500 (measured), 2.4x faster
SETTLE_ITERS, SETTLE_TOL_M, SETTLE_STEP_MAX_M = 5, 0.001, 0.010
TRACK_GAIN, TRACK_MAX_OFFSET_M = 2.0, 0.035   # continuous lateral drift correction during moves (1/s, m)
SETTLE_HOLD_S, SETTLE_MEASURE_S = 0.4, 0.2
SEED_ROLL_MARGIN_DEG = 10.0    # -X seed roll this far inside the roll limit
AROUND_NEAR_M = 0.05           # -X: closer than this to the start -> no around-path needed
IK_MAX_DQ = 0.6               # rad between start/contact/pressed solutions; a real branch flip is >1 rad


# ── Small math helpers ─────────────────────────────────────────────────
def pose_to_T(p, q_xyzw):
    T = np.eye(4)
    T[:3, :3] = Rot.from_quat(q_xyzw).as_matrix()
    T[:3, 3] = p
    return T


def T_inv(T):
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def xform(T, p):
    return T[:3, :3] @ p + T[:3, 3]


def average_T(Ts):
    """Mean translation + chordal mean rotation, and the max deviation of the
    samples from that mean (m, rad)."""
    P = np.array([T[:3, 3] for T in Ts])
    rots = Rot.from_matrix(np.array([T[:3, :3] for T in Ts]))
    mean_r = rots.mean()
    Tm = np.eye(4)
    Tm[:3, :3] = mean_r.as_matrix()
    Tm[:3, 3] = P.mean(axis=0)
    dp = float(np.max(np.linalg.norm(P - Tm[:3, 3], axis=1)))
    dr = float(np.max((mean_r.inv() * rots).magnitude()))
    return Tm, dp, dr


def pose_msg(p, R):
    m = Pose()
    m.position.x, m.position.y, m.position.z = map(float, p)
    x, y, z, w = Rot.from_matrix(R).as_quat()
    m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w = x, y, z, w
    return m


def fmt_v(v, scale=1000.0, unit="mm"):
    return "(" + ", ".join(f"{scale * x:+7.1f}" for x in v) + f") {unit}"


class KeyWatch:
    """Non-blocking single-key reads (cbreak) for abort keys during motion."""

    def __enter__(self):
        self.fd = sys.stdin.fileno()
        self.old = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        return self

    def __exit__(self, *a):
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)

    def pressed(self):
        if select.select([sys.stdin], [], [], 0)[0]:
            return sys.stdin.read(1)
        return None


class Abort(Exception):
    pass


# ── Node ───────────────────────────────────────────────────────────────
class ContactRig(Node):
    def __init__(self, allow_motion=False, arm=None, want_ik=False, base_motion=False):
        super().__init__("contact_force_episodes")
        self.lock = threading.Lock()
        self.model = mujoco.MjModel.from_xml_path(str(SCENE_PATH))
        self.data = mujoco.MjData(self.model)
        self.qadr = {self.model.joint(i).name: int(self.model.jnt_qposadr[i])
                     for i in range(self.model.njnt)}

        self.js = None            # (recv_time, {name: (pos, vel, eff)})
        self.js_names = []
        self.force = None         # (recv_time, np.array([f0, f1]))
        self.achieved = {}        # arm -> (recv_time, T_base_ee)
        self.live_state = None
        self.sample_cb = None     # called on every /joint_states message (recording)
        self.force_seq = 0        # counts load-cell messages (to tell fresh samples in 100 Hz rows)

        self.tf_buffer = tf2_ros.Buffer()
        # Separate node (spun on its own executor in main): high-rate /tf must
        # not starve the force/joint callbacks.
        self.tf_node = rclpy.create_node("contact_force_episodes_tf")
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self.tf_node)

        self.create_subscription(JointState, "/joint_states", self._on_js, 50)
        self.create_subscription(Float32MultiArray, FORCE_TOPIC, self._on_force, 50)
        for a, cfg in ARMS.items():
            self.create_subscription(PoseStamped, cfg["achieved"],
                                     lambda m, a=a: self._on_achieved(a, m), 10)
        try:
            from ffw_collision_checker.msg import SolverLiveState
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(SolverLiveState, "/ik_solver/live_state",
                                     self._on_live_state, qos)
        except ImportError:
            pass

        # AprilTag detection quality + raw board pose + camera intrinsics (auto mode checks)
        from std_msgs.msg import String as _Str
        from sensor_msgs.msg import CameraInfo
        from rclpy.qos import qos_profile_sensor_data
        self.tags = []            # (recv time, num_tags)
        self.board_base = None    # latest /head_camera/marker_board_pose position (base_link)
        self.cam_K = None
        self.create_subscription(_Str, "/head_camera/apriltag_telemetry", self._on_tel, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, "/head_camera/marker_board_pose",
                                 lambda m: setattr(self, "board_base", np.array(
                                     [m.pose.position.x, m.pose.position.y, m.pose.position.z])),
                                 qos_profile_sensor_data)
        self.create_subscription(CameraInfo, "/oakd/camera_info",
                                 lambda m: setattr(self, "cam_K", (np.array(m.k).reshape(3, 3), m.width, m.height)),
                                 qos_profile_sensor_data)
        # Publishers exist ONLY in motion mode: the passive modes can't command anything.
        self.allow_motion = allow_motion
        self.goal_pub = self.hold_pub = self.ik_client = None
        self.hold_active = False
        self.ik_pool, self.ik_pool_procs = [], []
        self.js_relay_pub = None
        if allow_motion or want_ik:
            from ffw_collision_checker.srv import SolveEePose
            self.SolveEePose = SolveEePose
            self.ik_client = self.create_client(SolveEePose, "/ik_shadow/solve_ee_pose")
        self.base_pub = None
        if allow_motion and base_motion:
            from geometry_msgs.msg import Twist
            self.Twist = Twist
            self.base_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        if allow_motion:
            self.goal_pub = self.create_publisher(PoseStamped, f"/quest/{arm}/ee_target_pose", 10)
            self.hold_pub = self.create_publisher(Bool, f"/spacemouse/{arm}/external_hold", 10)
            self.create_timer(0.2, self._hold_tick)

    def start_shadow_pool(self, n):
        """Start n extra ffw_ik_shadow_solver processes on /ik_shadow_<i>/solve_ee_pose
        (passive: they publish nothing) for parallel orientation checks."""
        # Run the solver binary directly (not via `ros2 run`, whose python wrapper
        # would sit in between) with PR_SET_PDEATHSIG, so the kernel kills every
        # pool solver whenever this script dies -- orphaned pools (16 extra
        # /joint_states readers) once throttled /joint_states to 35-70 Hz and
        # tripped joy_base's 80 Hz gate (base + head frozen).
        import ctypes
        from ament_index_python.packages import get_package_prefix
        exe = os.path.join(get_package_prefix("ffw_collision_checker"), "lib", "ffw_collision_checker",
                           "ffw_ik_shadow_solver")
        libc = ctypes.CDLL("libc.so.6", use_errno=True)

        def die_with_parent():
            libc.prctl(1, signal.SIGTERM)          # PR_SET_PDEATHSIG = 1
            os.setsid()
        tag = f"{os.getpid()}"
        # The pool must NOT subscribe to the robot's /joint_states: 8 extra network
        # readers halved it for everyone (98 -> 52 Hz measured). This process relays
        # its own subscription on a private local topic instead.
        relay = f"/contact_rig_{tag}/joint_states"
        if self.js_relay_pub is None:
            self.js_relay_pub = self.create_publisher(JointState, relay, 10)
        for i in range(n):
            srv = f"/ik_shadow_{tag}_{i}/solve_ee_pose"
            p = subprocess.Popen([exe, "--ros-args",
                                  "-r", f"__node:=ffw_ik_shadow_solver_{tag}_{i}",
                                  "-r", f"/ik_shadow/solve_ee_pose:={srv}",
                                  "-r", f"/joint_states:={relay}",
                                  # no TF from the robot either (8 more /tf readers); only the
                                  # inactive global limit box needs it and it fails open
                                  "-r", f"/tf:=/contact_rig_{tag}/tf_unused",
                                  "-r", f"/tf_static:=/contact_rig_{tag}/tf_static_unused"],
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                 preexec_fn=die_with_parent,
                                 # discover only this machine: all inputs are local, and 8
                                 # new participants discovering the robot's graph dipped
                                 # /joint_states to ~25-60 Hz for ~5 s at pool start
                                 env=dict(os.environ, ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST"))
            self.ik_pool_procs.append(p)
            self.ik_pool.append(self.create_client(self.SolveEePose, srv))
        t0 = time.monotonic()
        ready = [False] * n
        while not all(ready) and time.monotonic() - t0 < 20.0:
            ready = [c.service_is_ready() for c in self.ik_pool]
            time.sleep(0.2)
        self.ik_pool = [c for c, r in zip(self.ik_pool, ready) if r]
        # warm-up: a fresh solver answers "No /joint_states received yet" until its
        # seed arrives; only use it once it returns a real solve
        T_site, _, _ = self.fk("right")
        probe = self.SolveEePose.Request()
        probe.solve_right, probe.right_target = True, pose_msg(T_site[:3, 3], T_site[:3, :3])
        probe.max_iterations = 5
        warm = []
        for c in self.ik_pool:
            while time.monotonic() - t0 < 30.0:
                f = c.call_async(probe)
                while not f.done() and time.monotonic() - t0 < 30.0:
                    time.sleep(0.01)
                r = f.result() if f.done() else None
                if r is not None and r.iterations > 0:
                    warm.append(c)
                    break
                time.sleep(0.2)
        self.ik_pool = warm
        print(f"  shadow-solver pool: {len(self.ik_pool)}/{n} ready ({time.monotonic() - t0:.1f} s)")

    def stop_shadow_pool(self):
        procs, self.ik_pool_procs = self.ik_pool_procs, []
        for p in procs:
            try:
                os.killpg(p.pid, signal.SIGINT)
            except (ProcessLookupError, PermissionError):
                pass
        for p in procs:
            try:
                p.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except (ProcessLookupError, PermissionError):
                    pass

    # callbacks
    def _on_js(self, msg):
        now = time.monotonic()
        if self.js_relay_pub is not None:
            self.js_relay_pub.publish(msg)       # local feed for the shadow-solver pool
        d = {}
        for i, n in enumerate(msg.name):
            d[n] = (msg.position[i] if i < len(msg.position) else math.nan,
                    msg.velocity[i] if i < len(msg.velocity) else math.nan,
                    msg.effort[i] if i < len(msg.effort) else math.nan)
        with self.lock:
            self.js = (now, d)
            if not self.js_names:
                self.js_names = list(msg.name)
        cb = self.sample_cb
        if cb is not None:
            cb(now, msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, d)

    def _on_force(self, msg):
        if len(msg.data) < 2:
            return
        with self.lock:
            self.force = (time.monotonic(), np.array(msg.data[:2], dtype=float))
            self.force_seq += 1

    def _on_achieved(self, arm, msg):
        p = msg.pose.position
        q = msg.pose.orientation
        with self.lock:
            self.achieved[arm] = (time.monotonic(),
                                  pose_to_T([p.x, p.y, p.z], [q.x, q.y, q.z, q.w]))

    def _on_tel(self, msg):
        g = re.search(r"num_tags=(\d+)", msg.data)
        if g:
            with self.lock:
                self.tags.append((time.monotonic(), int(g.group(1))))
                del self.tags[:-200]

    def stop_base(self):
        if self.base_pub is not None:
            for _ in range(5):
                self.base_pub.publish(self.Twist())
                time.sleep(0.02)

    def _on_live_state(self, msg):
        self.live_state = msg

    def _hold_tick(self):
        if self.hold_active:
            self.hold_pub.publish(Bool(data=True))

    # state access
    def latest_force(self):
        with self.lock:
            return self.force

    def latest_js(self):
        with self.lock:
            return self.js

    def fk(self, arm, jsd=None):
        """Measured-joint FK: (T_base_site, ball centre in base_link, link7 pos).
        The MuJoCo world is the teleop goal frame (base_link)."""
        if jsd is None:
            js = self.latest_js()
            if js is None:
                return None
            jsd = js[1]
        cfg = ARMS[arm]
        with self.lock:
            for n, adr in self.qadr.items():
                if n in jsd and not math.isnan(jsd[n][0]):
                    self.data.qpos[adr] = jsd[n][0]
            mujoco.mj_kinematics(self.model, self.data)
            s = self.model.site(cfg["site"]).id
            T = np.eye(4)
            T[:3, :3] = self.data.site_xmat[s].reshape(3, 3).copy()
            T[:3, 3] = self.data.site_xpos[s].copy()
            link7 = self.data.xpos[self.model.body(cfg["link7"]).id].copy()
        tcp = xform(T, BALL_OFFSET_SITE)
        return T, tcp, link7

    def lookup(self, target, source):
        """(T_target_source, age_s) or None. Age uses the ROS clock."""
        try:
            t = self.tf_buffer.lookup_transform(target, source, rclpy.time.Time())
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException):
            return None
        tr, rq = t.transform.translation, t.transform.rotation
        T = pose_to_T([tr.x, tr.y, tr.z], [rq.x, rq.y, rq.z, rq.w])
        age = (self.get_clock().now() - rclpy.time.Time.from_msg(t.header.stamp)).nanoseconds * 1e-9
        return T, age

    def T_marker_base(self):
        r = self.lookup(MARKER_FRAME, BASE_FRAME)
        if r is None or r[1] > MARKER_STALE_S:
            return None
        return r[0]

    # motion primitives (allow_motion only)
    def publish_goal_ee(self, T_base_ee):
        m = PoseStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "map"
        m.pose = pose_msg(T_base_ee[:3, 3], T_base_ee[:3, :3])
        self.goal_pub.publish(m)

    def set_hold(self, on):
        self.hold_active = on
        for _ in range(3):
            self.hold_pub.publish(Bool(data=on))


def ee_from_tcp(tcp, R):
    """Site (IK goal) pose for a ball-centre position and a site orientation."""
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = tcp - R @ BALL_OFFSET_SITE
    return T


def wait_ready(node, need_marker=True, timeout=10.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        ok_js = node.latest_js() is not None
        ok_f = node.latest_force() is not None
        ok_m = (not need_marker) or node.T_marker_base() is not None
        if ok_js and ok_f and ok_m:
            return
        time.sleep(0.1)
    raise SystemExit(f"not ready after {timeout:.0f}s: joint_states={ok_js} "
                     f"force={ok_f} marker_tf={ok_m}")


# ── Recording ──────────────────────────────────────────────────────────
class Recorder:
    """Real-robot data only: one CSV row per /joint_states message (~100 Hz),
    every joint's position / velocity / effort plus the latest load-cell
    reading. Labels (phase / level / static) are set by the episode code.
    Keys starting with '_' (FK ball centre, for contact detection) stay in
    memory and are not written."""

    def __init__(self, node, arm, out_dir):
        self.node, self.arm = node, arm
        self.out_dir = Path(out_dir)
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self.rows = []
        self.phase, self.level, self.static = "idle", -1, 0
        self.goal_tcp = None      # kept for the episode code; not recorded
        self.axis_b = None
        self.F0 = np.zeros(2)
        self.t0 = time.monotonic()
        node.sample_cb = self._sample

    def _sample(self, t_recv, js_stamp, jsd):
        with self.node.lock:
            f = self.node.force
            seq = self.node.force_seq
        row = dict(t=t_recv - self.t0, js_stamp=js_stamp, phase=self.phase, level=self.level,
                   static=self.static)
        if f is not None:
            row.update(f0=f[1][0], f1=f[1][1], df0=f[1][0] - self.F0[0], df1=f[1][1] - self.F0[1],
                       f_age=t_recv - f[0], f_seq=seq)
        else:
            row.update(f0=math.nan, f1=math.nan, df0=math.nan, df1=math.nan, f_age=math.nan, f_seq=seq)
        row.update(cp_x=math.nan, cp_y=math.nan, cp_z=math.nan)   # filled below once the push axis is known
        for n in self.node.js_names:
            row[f"q_{n}"], row[f"qd_{n}"], row[f"eff_{n}"] = jsd.get(n, (math.nan,) * 3)
        fk = self.node.fk(self.arm, jsd)
        tcp = fk[1] if fk else np.full(3, np.nan)
        row["_tcp"] = tcp
        if self.axis_b is not None:
            # contact point on the ball (base_link, from the measured joints):
            # ball centre + radius along the push direction; moves as the pad flexes
            cp = tcp + BALL_RADIUS * self.axis_b
            row["cp_x"], row["cp_y"], row["cp_z"] = cp
        self.rows.append(row)

    def stop(self):
        self.node.sample_cb = None

    def save(self, meta):
        self.stop()
        if self.rows:
            keys = [k for k in self.rows[0].keys() if not k.startswith("_")]
            for r in self.rows:
                for k in r:
                    if k not in keys and not k.startswith("_"):
                        keys.append(k)
            with open(self.out_dir / "samples.csv", "w", newline="") as fh:
                w = csv.DictWriter(fh, fieldnames=keys, extrasaction="ignore")
                w.writeheader()
                w.writerows(self.rows)
        try:
            meta["git"] = subprocess.run(["git", "-C", str(PKG_DIR), "rev-parse", "--short", "HEAD"],
                                         capture_output=True, text=True).stdout.strip()
        except OSError:
            pass
        meta["model"] = str(SCENE_PATH)
        meta["n_samples"] = len(self.rows)
        with open(self.out_dir / "episode.json", "w") as fh:
            json.dump(meta, fh, indent=2, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
        print(f"  saved {len(self.rows)} samples -> {self.out_dir}")


def wait_force_settled(node, sensor=None, timeout=SETTLE_F_TIMEOUT_S):
    """Block until the last SETTLE_F_N load-cell samples agree within
    SETTLE_F_BAND_N (on `sensor`, or both), e.g. while the arm is still lifting
    off the pad after a fast retract. Returns the seconds waited."""
    t0 = time.monotonic()
    vals, last = [], None
    while time.monotonic() - t0 < timeout:
        f = node.latest_force()
        if f is not None and f[0] != last:
            last = f[0]
            used = [i for i in range(2) if i not in IGNORED_SENSORS]
            vals.append(f[1][used] if sensor is None else f[1][[sensor]])
            if len(vals) >= SETTLE_F_N and np.max(np.ptp(np.array(vals[-SETTLE_F_N:]), axis=0)) < SETTLE_F_BAND_N:
                break
        time.sleep(0.01)
    return time.monotonic() - t0


def tare(node, seconds=TARE_S, strict=True, sensor=None):
    """Robust zero: waits for the force to settle, then median + outlier
    rejection over a quiet window; also averages T_marker_base."""
    waited = wait_force_settled(node, sensor)
    fs, Ts = [], []
    last = None
    t0 = time.monotonic()
    while (time.monotonic() - t0 < seconds or len(fs) < TARE_MIN_SAMPLES) and time.monotonic() - t0 < max(TARE_MAX_S, seconds + 1.0):
        f = node.latest_force()
        if f is not None and f[0] != last:
            last = f[0]
            fs.append(f[1])
        T = node.T_marker_base()
        if T is not None:
            Ts.append(T)
        time.sleep(0.02)
    if len(fs) < TARE_MIN_SAMPLES or len(Ts) < 3:
        raise Abort(f"tare: too few samples (force {len(fs)}, marker {len(Ts)})")
    fs = np.array(fs)
    med = np.median(fs, axis=0)
    mad = np.median(np.abs(fs - med), axis=0)
    used = [i for i in range(fs.shape[1]) if i not in IGNORED_SENSORS]
    keep = np.all((np.abs(fs - med) <= np.maximum(0.3, 5.0 * 1.4826 * mad))[:, used], axis=1)
    dropped = int((~keep).sum())
    fs = fs[keep]
    Tm, dp, dr = average_T(Ts)
    msg = (f"tare: F0 = ({fs[:, 0].mean():+.2f}, {fs[:, 1].mean():+.2f}) N"
           + (f" ({dropped} outlier{'s' if dropped > 1 else ''} dropped)" if dropped else "")
           + (f" [waited {waited:.1f} s to settle]" if waited > 0.5 else "") + ", "
           f"sigma = ({fs[:, 0].std():.3f}, {fs[:, 1].std():.3f}) N; "
           f"marker spread {dp * 1000:.1f} mm / {math.degrees(dr):.2f} deg")
    print("  " + msg)
    if dp > MARKER_SPREAD_M * MARKER_SPREAD_SCALE or dr > MARKER_SPREAD_RAD * MARKER_SPREAD_SCALE:
        if strict:
            raise Abort("marker pose not steady during tare (robot or board moving?)")
        print("  WARNING: marker pose spread above limit")
    return fs.mean(axis=0), fs.std(axis=0), Tm


def fit_contact(rows, sensor, axis_b, p_start, F_min=1.0):
    """Contact from the loaded part of the approach: fit dF = k (d - d0) on
    the FK ball-centre displacement d along the axis, extrapolate to dF = 0.
    Falls back to the first threshold crossing if the fit has < 4 points."""
    d = np.array([(r["_tcp"] - p_start) @ axis_b for r in rows])
    dF = np.abs(np.array([r[f"df{sensor}"] for r in rows]))
    pk = int(np.argmax(dF))
    sel = [i for i in range(pk + 1) if dF[i] >= F_min]
    P = np.array([r["_tcp"] for r in rows])
    if len(sel) >= 4 and np.ptp(d[sel]) > 1e-4:
        k, c = np.polyfit(d[sel], dF[sel], 1)
        d0 = -c / k
        method = "fit"
    else:
        k = float("nan")
        d0 = d[sel[0]] if sel else d[pk]
        method = "threshold"
    lat = P[sel] - p_start if sel else P[[pk]] - p_start
    lat = (lat - np.outer(lat @ axis_b, axis_b)).mean(axis=0)
    p_c = p_start + d0 * axis_b + lat
    return dict(p_contact=p_c, d0=float(d0), k_N_per_mm=float(k) / 1000.0,
                method=method, n_fit=len(sel), peak_N=float(dF[pk]))


def load_contacts():
    if CONTACTS_FILE.exists():
        return json.loads(CONTACTS_FILE.read_text())
    return {}


def session_dir(tag):
    d = RECORD_ROOT / f"contact_{datetime.now():%Y%m%d}" / f"{tag}_{datetime.now():%H%M%S}"
    return d


# ── Mode: monitor ──────────────────────────────────────────────────────
def run_monitor(node, args):
    print("monitor (passive, publishes nothing). Ctrl-C to quit.\n")
    wait_ready(node, need_marker=False)
    while True:
        f = node.latest_force()
        now = time.monotonic()
        lines = [f"force  f0 {f[1][0]:+7.2f} N  f1 {f[1][1]:+7.2f} N  (age {now - f[0]:.2f}s)"]
        r = node.lookup(MARKER_FRAME, BASE_FRAME)
        T_mb = None
        if r is None:
            lines.append("marker TF base_link->marker_frame: MISSING")
        else:
            T_bm = T_inv(r[0])
            T_mb = r[0]
            yaw = math.degrees(math.atan2(T_bm[1, 0], T_bm[0, 0]))
            lines.append(f"marker in base_link {fmt_v(T_bm[:3, 3])}  yaw {yaw:+.2f} deg  (age {r[1]:.2f}s)")
        for arm, cfg in ARMS.items():
            fk = node.fk(arm)
            if fk is None:
                continue
            T, tcp, link7 = fk
            s = f"{arm:5s} ball base {fmt_v(tcp)}"
            if T_mb is not None:
                s += f"  marker {fmt_v(xform(T_mb, tcp))}"
            chk = []
            tfl = node.lookup(BASE_FRAME, cfg["link7"])
            if tfl is not None:
                chk.append(f"FK-TF link7 {np.linalg.norm(tfl[0][:3, 3] - link7) * 1000:.1f} mm")
            with node.lock:
                ach = node.achieved.get(arm)
            if ach is not None:
                chk.append(f"FK-solver site {np.linalg.norm(ach[1][:3, 3] - T[:3, 3]) * 1000:.1f} mm")
            lines.append(s + ("   [" + ", ".join(chk) + "]" if chk else ""))
        if node.live_state is not None:
            lines.append(f"solver frozen: {', '.join(node.live_state.frozen_joints) or '-'}")
        print("\033[2J\033[H" + "\n".join(lines), flush=True)
        time.sleep(0.5)


# ── Mode: calibrate (passive) ──────────────────────────────────────────
def run_calibrate(node, args):
    sensor, axis_m = DIRECTIONS[args.dir]
    other = 1 - sensor
    print(f"calibrate {args.arm} {args.dir} -> sensor {sensor}  (passive: this script publishes nothing)")
    wait_ready(node)
    input(f"\nJog the {args.arm} ball ~20 mm off the pad (ball surface), let it settle, press Enter to tare...")
    F0, sig, T_mb = tare(node, strict=False)
    T_bm = T_inv(T_mb)
    axis_b = T_bm[:3, :3] @ axis_m
    T_site, p_start, _ = node.fk(args.arm)
    thr = max(CONTACT_MIN_N, 5.0 * sig[sensor])
    rec = Recorder(node, args.arm, session_dir(f"{args.arm}_{args.dir.replace('+', 'p').replace('-', 'm')}_calib"))
    rec.F0 = F0
    rec.phase = "manual_push"
    print(f"\nContact threshold {thr:.2f} N on sensor {sensor}. Push axis in base_link {fmt_v(axis_b, 1.0, '')}")
    print(f"Now jog SLOWLY along {args.dir} (marker) into the pad, e.g. precision mode.")
    print("Aim for ~10-15 N, then back off. Press Enter when clear of the pad.\n")
    onset, consec, warned = None, 0, False
    done = threading.Event()
    threading.Thread(target=lambda: (input(), done.set()), daemon=True).start()
    while not done.is_set():
        time.sleep(0.1)
        if not rec.rows:
            continue
        r = rec.rows[-1]
        dF = r[f"df{sensor}"]
        d = r["_tcp"] - p_start
        along = d @ axis_b
        lat = np.linalg.norm(d - along * axis_b)
        if abs(dF) > thr:
            consec += 1
            if onset is None and consec >= CONTACT_CONSEC:
                onset = len(rec.rows) - CONTACT_CONSEC
                print(f"\n  CONTACT at {along * 1000:+.1f} mm along axis")
        else:
            consec = 0
        flag = ""
        if abs(dF) > 25.0:
            flag = "  <<< BACK OFF"
            if not warned:
                print("\a", end="")
                warned = True
        print(f"\r  dF{sensor} {dF:+7.2f} N  dF{other} {r[f'df{other}']:+6.2f} N  "
              f"along {along * 1000:+6.1f} mm  lateral {lat * 1000:4.1f} mm{flag}      ", end="", flush=True)
    print()
    rec.stop()
    if onset is None:
        rec.save(dict(mode="calibrate", arm=args.arm, dir=args.dir, sensor=sensor, result="no_contact"))
        print("No contact detected; nothing stored.")
        return
    res = fit_contact(rec.rows, sensor, axis_b, p_start)
    peak_row = max(rec.rows, key=lambda r: abs(r[f"df{sensor}"]))
    force_sign = float(np.sign(peak_row[f"df{sensor}"]))
    p_c_m = xform(T_mb, res["p_contact"])
    R_site_m = T_mb[:3, :3] @ T_site[:3, :3]
    entry = dict(
        arm=args.arm, dir=args.dir, sensor=sensor, axis_marker=axis_m.tolist(),
        ball_centre_at_contact_marker=p_c_m.tolist(),
        pad_point_marker=(p_c_m + BALL_RADIUS * axis_m).tolist(),
        site_quat_marker_xyzw=Rot.from_matrix(R_site_m).as_quat().tolist(),
        force_sign=force_sign, stiffness_N_per_mm=res["k_N_per_mm"], method=res["method"],
        n_fit=res["n_fit"], peak_N=res["peak_N"], F0=F0.tolist(), F_sigma=sig.tolist(),
        T_marker_base=T_mb.tolist(), recorded=datetime.now().isoformat(timespec="seconds"),
        episode_dir=str(rec.out_dir))
    rec.save(dict(mode="calibrate", **entry))
    print(f"\n  contact ({res['method']}, {res['n_fit']} pts): ball centre marker {fmt_v(p_c_m)}")
    print(f"  base_link {fmt_v(res['p_contact'])}, start-to-contact {res['d0'] * 1000:.1f} mm, "
          f"stiffness {res['k_N_per_mm']:.2f} N/mm, force sign {force_sign:+.0f}, peak {res['peak_N']:.1f} N")
    if args.no_store:
        return
    if input("Store this contact? [y/N] ").strip().lower() == "y":
        c = load_contacts()
        c[f"{args.arm}:{args.dir}"] = entry
        CONTACTS_FILE.write_text(json.dumps(c, indent=2))
        print(f"  stored -> {CONTACTS_FILE}")


# ── Mode: episode (commands the robot) ────────────────────────────────
class Episode:
    def __init__(self, node, args, contact):
        self.node, self.args, self.c = node, args, contact
        self.arm = args.arm
        self.sensor = contact["sensor"]
        self.other = 1 - self.sensor
        self.axis_m = np.array(contact["axis_marker"])
        self.F0 = np.zeros(2)
        self.rec = None
        self.keys = None
        self.goal_tcp = None
        self.R_goal = None
        self.stop_after = False
        self.measured_contact = None
        self.around = None               # (B, A) base_link waypoints for -X, set by set_around()
        self.search_iters = SEARCH_IK_ITERS   # candidate-check IK iterations (500 when solving from far away)
        self.press_max = (getattr(args, "press_max_mm", None) or PRESS_MAX_M * 1000) / 1000.0
        self.travel_max = (getattr(args, "max_travel_mm", None) or BALL_TRAVEL_MAX_M * 1000) / 1000.0
        self.clear_mode = getattr(args, "clear_dir", "away") or "away"
        self.clear_b = None               # unit clearance direction in base_link, set by rebuild()
        self.step_max = (getattr(args, "step_max_mm", None) or STEP_MAX_M * 1000) / 1000.0
        self.hold_s = getattr(args, "hold_s", None) or HOLD_S
        self.static_s = min(STATIC_S, self.hold_s * (STATIC_S / HOLD_S))
        self.load_speed = (getattr(args, "load_speed_mm_s", None) or LOAD_STEP_SPEED * 1000) / 1000.0
        self.k_prior = (getattr(args, "k_prior_n_mm", None) or K_PRIOR_N_PER_M / 1000) * 1000.0
        self.clear_dist = AUTO_LIFT_M
        self._f_cur = self._f_prev = None
        self._f_last_t = None
        # stop / abort forces: --stop-n (default 73.6 N, 45 N for +Z: pushing up from
        # underneath trips the wrist stall protection sooner); abort keeps the margin
        self.f_stop = getattr(args, "stop_n", None) or F_STOP_N
        self.f_abort = self.f_stop + (F_ABORT_N - F_STOP_N)
        self.goal_offset = np.zeros(3)   # IK-residual compensation, per orientation (settle())
        self.contact_actual = None     # measured ball centre at first contact, this episode
        self.F_max = 0.0
        self.heat = np.zeros(7)        # per-joint overload integral (update_heat)
        self._heat_t = None
        self.dither_m = (getattr(args, "dither_mm", None) or 0.0) / 1000.0

    # geometry
    def _set_clear(self):
        """Clearance moves: 'away' = straight back from the pad (against the push);
        'up' = straight up in base_link (e.g. +-Y: lift over instead of sideways)."""
        if self.clear_mode == "up":
            self.clear_b, self.clear_dist = np.array([0.0, 0.0, 1.0]), AUTO_CLEAR_UP_M
        elif self.clear_mode == "down":
            self.clear_b, self.clear_dist = np.array([0.0, 0.0, -1.0]), AUTO_CLEAR_DOWN_M
        else:
            self.clear_b, self.clear_dist = -self.axis_b / np.linalg.norm(self.axis_b), AUTO_LIFT_M

    def rebuild(self, T_mb):
        T_bm = T_inv(T_mb)
        self.T_mb, self.T_bm = T_mb, T_bm
        self.axis_b = T_bm[:3, :3] @ self.axis_m
        self.contact_b = xform(T_bm, np.array(self.c["ball_centre_at_contact_marker"]))
        self.start_b = self.contact_b - START_GAP_M * self.axis_b
        self.R_stored_b = T_bm[:3, :3] @ Rot.from_quat(self.c["site_quat_marker_xyzw"]).as_matrix()
        self._set_clear()

    def candidates(self):
        T_site, _, _ = self.node.fk(self.arm)
        out = [("current", T_site[:3, :3])]
        perp = np.cross(self.axis_b, [0, 0, 1.0])
        if np.linalg.norm(perp) < 1e-3:
            perp = np.cross(self.axis_b, [1.0, 0, 0])
        perp /= np.linalg.norm(perp)
        for yaw in SEARCH_YAW_DEG:
            for tilt in SEARCH_TILT_DEG:
                R = (Rot.from_rotvec(math.radians(tilt) * perp) *
                     Rot.from_rotvec(math.radians(yaw) * self.axis_b)).as_matrix() @ self.R_stored_b
                out.append((f"stored yaw{yaw:+d} tilt{tilt:+d}", R))
        return out

    def ik(self, T_ee, client=None, max_iterations=0):
        req = self.node.SolveEePose.Request()
        req.max_iterations = max_iterations          # 0 = the solver's default (500)
        tgt = pose_msg(T_ee[:3, 3], T_ee[:3, :3])
        if self.arm == "left":
            req.solve_left, req.left_target = True, tgt
        else:
            req.solve_right, req.right_target = True, tgt
        req.skip_goal_constraints = False
        fut = (client or self.node.ik_client).call_async(req)
        t0 = time.monotonic()
        while not fut.done():
            if time.monotonic() - t0 > 5.0:
                return None
            time.sleep(0.005)
        return fut.result()

    def check_candidates_parallel(self, cands):
        """check_candidate over (name, R) pairs on the node's shadow-solver pool,
        one worker thread per solver. Returns [(name, R, ok, info)] in order."""
        import queue
        from concurrent.futures import ThreadPoolExecutor
        clients = self.node.ik_pool or [self.node.ik_client]
        free = queue.Queue()
        for c in clients:
            free.put(c)

        def work(item):
            name, R = item
            c = free.get()
            try:
                ok, info, _ = self.check_candidate(R, c)
            finally:
                free.put(c)
            return name, R, ok, info
        with ThreadPoolExecutor(max_workers=len(clients)) as ex:
            return list(ex.map(work, cands))

    def check_candidate(self, R, client=None):
        sols, info = [], []
        for name, tcp in (("start", self.start_b), ("contact", self.contact_b),
                          ("pressed", self.contact_b + self.press_max * self.axis_b)):
            res = self.ik(ee_from_tcp(tcp, R), client, self.search_iters)
            if res is None:
                return False, "shadow solver timeout", None
            if res.iterations == 0 and not res.success:
                return False, f"shadow solver not ready: {res.message}", None
            side = "left" if self.arm == "left" else "right"
            dist, rot = getattr(res, f"{side}_dist_to_goal"), getattr(res, f"{side}_rot_to_goal")
            clamped = getattr(res, f"{side}_clamped")
            info.append(f"{name}: {dist * 1000:.1f}mm {math.degrees(rot):.1f}deg clr {res.min_collision_dist * 1000:.0f}mm")
            if clamped or dist > IK_POS_TOL or rot > IK_ROT_TOL or res.min_collision_dist < IK_MIN_CLEARANCE:
                return False, f"{name} fails ({'clamped, ' if clamped else ''}{info[-1]})", None
            q = dict(zip(res.solution.name, res.solution.position))
            sols.append(np.array([q.get(j, math.nan) for j in ARMS[self.arm]["joints"]]))
        dq = max(np.max(np.abs(sols[1] - sols[0])), np.max(np.abs(sols[2] - sols[1])))
        if dq > IK_MAX_DQ:
            return False, f"branch jump {dq:.2f} rad", None
        return True, "; ".join(info), sols

    # checks + motion
    def safety(self):
        f = self.node.latest_force()
        js = self.node.latest_js()
        now = time.monotonic()
        if f is None or now - f[0] > FORCE_STALE_S:
            raise Abort("force stale")
        if js is None or now - js[0] > JOINT_STALE_S:
            raise Abort("joint_states stale")
        self.update_heat(js[1])
        hf = self.heat_frac()
        if np.max(hf) >= 1.0:
            j = int(np.argmax(hf))
            raise Abort(f"J{j + 1} overload budget used up ({self.heat[j]:.1f} of {HEAT_SURVIVED[j]:.1f}, "
                        f"the most any good press survived) -- let it cool")
        dF = f[1] - self.F0
        # Spike filter: the Z cell throws single-sample bit-error spikes (exact
        # multiples of 51.37 N, back to normal on the next sample). A limit only
        # counts when the last TWO fresh samples both exceed it (hi = smaller
        # magnitude of the two); "fell below" checks use the larger (lo).
        if f[0] != self._f_last_t:
            self._f_prev, self._f_last_t = self._f_cur, f[0]
            self._f_cur = f[1].copy()
        prev = self._f_prev if self._f_prev is not None else self._f_cur
        a, b = np.abs(self._f_cur - self.F0), np.abs(prev - self.F0)
        hi, lo = np.minimum(a, b), np.maximum(a, b)
        raw_hi = np.minimum(np.abs(self._f_cur), np.abs(prev))
        if hi[self.sensor] > self.f_abort:
            raise Abort(f"force {dF[self.sensor]:+.1f} N > {self.f_abort:.1f} N")
        used = [i for i in range(2) if i not in IGNORED_SENSORS]
        if np.max(raw_hi[used]) > F_SAT_FRAC * FORCE_FULL_SCALE_N:
            raise Abort(f"load cell near saturation ({np.round(raw_hi, 1).tolist()} N on 2 samples)")
        if self.other not in IGNORED_SENSORS and hi[self.other] > OFF_AXIS_ABORT_N:
            raise Abort(f"off-axis force {dF[self.other]:+.1f} N (2 samples)")
        if self.contact_actual is not None:
            _, tcp, _ = self.node.fk(self.arm, js[1])
            travel = (tcp - self.contact_actual) @ self.axis_b
            if travel > self.travel_max:
                raise Abort(f"ball travelled {travel * 1000:.1f} mm past first contact")
            F = lo[self.sensor]                       # both of the last 2 samples must be low
            if self.rec is not None and self.rec.phase == "load":
                self.F_max = max(self.F_max, hi[self.sensor])   # a lone spike can't raise the max
                if self.F_max > SLIP_MIN_N and F < (1.0 - SLIP_DROP_FRAC) * self.F_max:
                    raise Abort(f"force fell {self.F_max:.1f} -> {F:.1f} N while loading (slip?)")
        k = self.keys.pressed() if self.keys else None
        if k in (" ", "q"):
            raise Abort("operator key")
        if k == "s":
            self.stop_after = True
            print("  (will stop after this episode)")
        return dF

    def send(self, tcp, dither=None):
        """tcp is where the REAL ball should be; goal_offset (from settle())
        compensates the IK solver's steady residual for this orientation. dither is a
        transient offset sent on top without moving the goal."""
        self.goal_tcp = tcp
        if self.rec:
            self.rec.goal_tcp = tcp
        extra = dither if dither is not None else 0.0
        self.node.publish_goal_ee(ee_from_tcp(tcp + self.goal_offset + extra, self.R_goal))

    def update_heat(self, jsd):
        """Leaky per-joint overload integral; see HEAT_SURVIVED."""
        now = time.monotonic()
        dt = 0.0 if self._heat_t is None else min(now - self._heat_t, 0.1)
        self._heat_t = now
        I = np.array([abs(jsd.get(n, (0.0, 0.0, 0.0))[2]) for n in ARMS[self.arm]["joints"]]) * EFF_TO_A
        self.heat = self.heat * math.exp(-dt / HEAT_TAU_S) + np.maximum(0.0, (I / I_RATED_A) ** 2 - 1.0) * dt
        return I

    def heat_frac(self):
        return self.heat / HEAT_SURVIVED

    def currents(self):
        js = self.node.latest_js()
        if js is None:
            return None
        return np.array([js[1].get(n, (0.0, 0.0, 0.0))[2] for n in ARMS[self.arm]["joints"]]) * EFF_TO_A

    def set_around(self, T_mb, front_contact_m, side_sign, around_m, front_m):
        """Waypoints (base_link) for reaching behind the pad: side point A is the start
        moved `around_m` sideways (robot left = +1 / right = -1, level with the floor);
        front point B is A moved along the push axis to `front_m` in front of the pad's
        front face (from the +X probe's contact)."""
        T_bm = T_inv(T_mb)
        a = self.axis_b / np.linalg.norm(self.axis_b)                 # push direction (-X: towards the robot)
        side = np.cross([0, 0, 1.0], a)                               # horizontal, perpendicular to the push
        side /= np.linalg.norm(side)
        if side[1] * side_sign < 0:                                   # make it point to the requested robot side
            side = -side
        A = self.start_b + around_m * side
        c_front = xform(T_bm, np.array(front_contact_m))              # ball centre touching the FRONT face
        target = c_front + front_m * a                                # front_m further towards the robot
        B = A + ((target - A) @ a) * a
        self.around = (B, A)

    def rotate_in_place(self, R_target):
        """Slerp the orientation to R_target at REORIENT_RATE_DEG_S, ball centre fixed."""
        R0, R1 = Rot.from_matrix(self.R_goal), Rot.from_matrix(R_target)
        ang = (R0.inv() * R1).magnitude()
        n = max(1, int(math.ceil(ang / (math.radians(REORIENT_RATE_DEG_S) * CTRL_DT))))
        sl = Slerp([0, 1], Rot.concatenate([R0, R1]))
        for i in range(1, n + 1):
            self.safety()
            self.R_goal = sl([i / n]).as_matrix()[0]
            self.send(self.goal_tcp)
            time.sleep(CTRL_DT)
        self.R_goal = R_target

    def sideways_dir(self):
        """-X: horizontal direction from the side point A into the gap behind the pad."""
        B, A = self.around
        d = self.start_b - A
        d[2] = 0.0
        return d / np.linalg.norm(d)

    def leave_around(self):
        """-X: from behind the pad back out the same way (start -> side -> front)."""
        if self.around is None:
            return
        B, A = self.around
        self.move(self.start_b, MOVE_SPEED)
        self.move(A, MOVE_SPEED)
        self.move(B, MOVE_SPEED)
        self.hold(0.3, 0.0)

    def refine_contact_depth(self):
        """Take only the DEPTH of the last measured contact; x,y stay on the saved
        pad centre (feeding the measured x,y back as a goal ratchets by the IK
        residual every press: +4, +8, +12 mm seen)."""
        a = self.axis_b
        self.contact_b = self.contact_b + ((self.measured_contact - self.contact_b) @ a) * a
        self.start_b = self.contact_b - START_GAP_M * a

    def settle(self, target, iters=SETTLE_ITERS, tol=SETTLE_TOL_M):
        """Closed loop on the measured ball: hold, measure (joint FK), shift the
        goal by the remaining error; repeat until within tol. The resulting
        goal_offset stays applied for the moves that follow."""
        err = np.zeros(3)
        for _ in range(iters):
            self.hold(SETTLE_HOLD_S, 0.0)
            pts = []
            t_end = time.monotonic() + SETTLE_MEASURE_S
            while time.monotonic() < t_end:
                self.safety()
                self.send(target)
                _, tcp, _ = self.node.fk(self.arm)
                pts.append(tcp)
                time.sleep(CTRL_DT)
            err = target - np.mean(pts, axis=0)
            if np.linalg.norm(err) < tol:
                break
            n = np.linalg.norm(err)
            self.goal_offset = self.goal_offset + (err if n <= SETTLE_STEP_MAX_M else err * SETTLE_STEP_MAX_M / n)
        return float(np.linalg.norm(err))

    def move(self, target, speed, until=None):
        """Straight ball-centre line from the current goal at `speed`, 100 Hz,
        with safety checks every tick. until(dF) -> True stops early."""
        p0 = self.goal_tcp.copy()
        L = np.linalg.norm(target - p0)
        n = max(1, int(math.ceil(L / (speed * CTRL_DT))))
        u = (target - p0) / L if L > 1e-9 else None
        for i in range(1, n + 1):
            t_tick = time.monotonic()
            dF = self.safety()
            if until is not None and until(dF):
                return True
            self.track(u)
            self.send(p0 + (target - p0) * (i / n))
            time.sleep(max(0.0, CTRL_DT - (time.monotonic() - t_tick)))
        return False

    def track(self, u):
        """Continuous drift correction: nudge goal_offset by the real ball's error
        PERPENDICULAR to the travel direction u (and to the push axis while in
        contact), so the IK residual changing along a path (e.g. near the reach
        limit behind the pad: ~10 mm rise over 20 mm) can't carry the ball off line.
        Along-path lag and the pad's push-back are left alone."""
        if not TRACK_GAIN or self.goal_tcp is None:
            return
        _, tcp, _ = self.node.fk(self.arm)
        e = self.goal_tcp - tcp
        for v in (u, self.axis_b if self.contact_actual is not None else None):
            if v is not None:
                v = v / np.linalg.norm(v)
                e = e - (e @ v) * v
        self.goal_offset = self.goal_offset + TRACK_GAIN * CTRL_DT * e
        n = np.linalg.norm(self.goal_offset)
        if n > TRACK_MAX_OFFSET_M:
            self.goal_offset *= TRACK_MAX_OFFSET_M / n

    def hold(self, seconds, static_tail):
        """Hold the goal. In contact with --dither-mm, the goal oscillates along the push
        axis with exactly 2 periods in the static tail, so the joints keep slipping
        instead of sticking anywhere in their friction band; a whole-cycle average of
        the static rows is then mid-band."""
        t0 = time.monotonic()
        u_hold = None
        period = static_tail / 2.0 if static_tail > 0 else 0.0
        while time.monotonic() - t0 < seconds:
            t = time.monotonic() - t0
            if self.rec:
                self.rec.static = int(t >= seconds - static_tail)
            self.safety()
            dither = None
            if self.contact_actual is not None:
                self.track(u_hold)            # in contact: lateral only (push axis excluded)
                if self.dither_m > 0.0 and period > 0.0:
                    dither = self.dither_m * math.sin(2.0 * math.pi * t / period) * self.axis_b
            self.send(self.goal_tcp, dither)
            time.sleep(CTRL_DT)
        if self.rec:
            self.rec.static = 0

    def mean_force(self, since_row):
        v = [r[f"df{self.sensor}"] for r in self.rec.rows[since_row:] if r["static"]]
        return abs(float(np.median(v))) if v else float("nan")      # median: immune to lone spikes

    def mean_current(self, since_row):
        """Mean joint currents (A) over the static rows since since_row."""
        rows = [r for r in self.rec.rows[since_row:] if r["static"]]
        if not rows:
            return None
        return np.array([[r.get(f"eff_{n}", math.nan) for n in ARMS[self.arm]["joints"]]
                         for r in rows], float).mean(axis=0) * EFF_TO_A

    def backoff(self, base, levels, I_contact, i_level, back_up):
        """Zig-zag unload after loading level k: back off to a lower force, hold, and
        (back_up) return to level k's depth to continue. The back-off force is at least
        one level down, and low enough that every joint's current -- predicted linearly
        from the contact current to this level's current -- stays <= BACKOFF_I_FRAC of
        rated, so the unloading holds add no time above rated current."""
        k = len(levels) - 1
        d_k, F_k = levels[k]
        F_one = levels[k - 1][1] if k >= 1 else 0.5 * F_k
        s = F_one / F_k if F_k > 0 else 0.0
        I_k = self.mean_current(i_level)
        if I_contact is not None and I_k is not None:
            dI = I_k - I_contact
            for j in range(len(dI)):
                if abs(dI[j]) > 1e-6:
                    # |I_contact + s*dI| <= frac*rated  ->  largest allowed s for this joint
                    lim = BACKOFF_I_FRAC * I_RATED_A[j]
                    s_hi = max((lim - I_contact[j]) / dI[j], (-lim - I_contact[j]) / dI[j])
                    s = min(s, max(0.0, s_hi))
        F_t = s * F_k
        if F_t < BACKOFF_MIN_N:
            print(f"    back-off skipped: the safe back-off force {F_t:.1f} N is too low")
            return
        # force -> goal depth, from the loading levels (contact at depth 0, force 0)
        ds = [0.0] + [lv[0] for lv in levels]
        Fs = [0.0] + [lv[1] for lv in levels]
        order = np.argsort(Fs)
        d_t = float(np.interp(F_t, np.array(Fs)[order], np.array(ds)[order]))
        rec = self.rec
        rec.phase = "backoff"
        rec.level = BACKOFF_LEVEL0 + k
        self.move(base + d_t * self.axis_b, self.load_speed)
        i0 = len(rec.rows)
        self.hold(self.hold_s, self.static_s)
        F_b = self.mean_force(i0)
        self._backoffs.append((k, d_t, F_b))
        print(f"    back-off {k:2d}: depth {d_t * 1000:5.2f} mm  F {F_b:6.2f} N (target {F_t:.1f})"
              f"  heat {100 * float(np.max(self.heat_frac())):.0f}%")
        if back_up:
            rec.level = -2
            self.move(base + d_k * self.axis_b, self.load_speed)
        rec.phase = "load"
        self.F_max = 0.0      # slip check restarts from here: the back-off dropped the force on purpose

    def go_to_start(self, via_lift=0.0):
        """From the current achieved pose, straight ball-centre line to the
        start with the orientation slerped along the way. The ball centre is
        the IK point, so a pure re-orientation at the start leaves the ball
        where it is."""
        with self.node.lock:
            ach = self.node.achieved.get(self.arm)
        if ach is None:
            raise Abort("no achieved pose from the solver")
        T_now = ach[1]
        tcp_now = xform(T_now, BALL_OFFSET_SITE)
        self.goal_offset = np.zeros(3)   # new orientation -> new residual; re-learnt below
        R_from = T_now[:3, :3]
        if self.around is not None and np.linalg.norm(tcp_now - self.start_b) > AROUND_NEAR_M:
            # -X: the start is BEHIND the pad. Go to the front point B, turn there (free
            # space) to the press orientation -- tool pointing sideways into the gap --
            # then B -> side point A -> start with that orientation held.
            B, A = self.around
            self.goal_tcp = tcp_now.copy()
            self.R_goal = T_now[:3, :3]
            print(f"  around the pad: front {fmt_v(B)} (turn sideways) -> side {fmt_v(A)} -> start")
            self.move(B, MOVE_SPEED)
            self.rotate_in_place(self.R_goal_target)
            for wp in (A, self.start_b):
                self.move(wp, MOVE_SPEED)
            tcp_now = self.start_b.copy()
            R_from = self.R_goal_target
        elif via_lift > 0.0:
            # come in from above: first to the point via_lift back along the push
            # axis over the start, then straight down to the start (auto mode)
            via_lift = self.clear_dist
            above = self.start_b + via_lift * self.clear_b
            h_now = (tcp_now - self.start_b) @ self.clear_b
            if h_now < via_lift:          # rise first if we are lower than that
                self.goal_tcp = tcp_now.copy()
                self.move(tcp_now + (via_lift - h_now) * self.clear_b, MOVE_SPEED)
                tcp_now = self.goal_tcp.copy()
            self.goal_tcp = tcp_now.copy()
            self.R_goal = T_now[:3, :3]
            self.move(above, MOVE_SPEED)
            tcp_now = above
        if via_lift > 0.0:
            R_from = T_now[:3, :3]
        R0, R1 = Rot.from_matrix(R_from), Rot.from_matrix(self.R_goal_target)
        L = np.linalg.norm(self.start_b - tcp_now)
        ang = (R0.inv() * R1).magnitude()
        n = max(1, int(math.ceil(max(L / (MOVE_SPEED * CTRL_DT), ang / (math.radians(REORIENT_RATE_DEG_S) * CTRL_DT)))))
        sl = Slerp([0, 1], Rot.concatenate([R0, R1]))
        for i in range(1, n + 1):
            s = i / n
            self.safety()
            self.R_goal = sl([s]).as_matrix()[0]
            self.send(tcp_now + (self.start_b - tcp_now) * s)
            time.sleep(CTRL_DT)
        self.R_goal = self.R_goal_target
        e = self.settle(self.start_b)
        print(f"  at start: real ball {e * 1000:.1f} mm from target "
              f"(IK-residual compensation {fmt_v(self.goal_offset)})")

    def run_one(self, tag, meta):
        self.rec = Recorder(self.node, self.arm, session_dir(tag))
        rec = self.rec
        rec.goal_tcp = self.goal_tcp
        rec.axis_b = self.axis_b
        self.contact_actual = None
        self.F_max = 0.0
        result = dict(meta)
        try:
            rec.phase = "tare"
            self.F0, sig, T_mb = tare(self.node)
            self.T_mb_ep = T_mb
            rec.F0 = self.F0
            drift_m = np.linalg.norm(xform(T_mb, self.contact_b) - np.array(self.c["ball_centre_at_contact_marker"]))
            result.update(F0=self.F0, F_sigma=sig, T_marker_base=T_mb, marker_contact_drift_m=drift_m)
            thr = max(CONTACT_MIN_N, 5.0 * sig[self.sensor])
            consec = [0]

            def contact(dF):
                consec[0] = consec[0] + 1 if abs(dF[self.sensor]) > thr else 0
                return consec[0] >= CONTACT_CONSEC

            # re-learn the IK residual for this orientation right before the push
            rec.phase = "settle"
            self.settle(self.start_b)
            rec.phase = "approach"
            hit = self.move(self.contact_b - 0.005 * self.axis_b, APPROACH_FAST, until=contact)
            if not hit:
                # Judge the overrun on the MEASURED ball, not the goal: pushing up (+Z)
                # the real ball sags short of the goal, so a goal-based +8 mm limit gave
                # up before the ball reached the pad. The goal may run up to
                # APPROACH_GOAL_EXTRA_M further to get the real ball there.
                def contact_or_overrun(dF):
                    if contact(dF):
                        return True
                    _, tcp_m, _ = self.node.fk(self.arm)
                    lead = (self.goal_tcp - tcp_m) @ self.axis_b
                    if lead > APPROACH_BLOCKED_M:
                        # real ball stopped while the goal kept going, with no force on the
                        # cell: blocked by something else (pad frame?) -- don't push on
                        raise Abort(f"ball blocked: goal {lead * 1000:.0f} mm ahead of the real ball, "
                                    f"no load-cell force")
                    over[0] = (tcp_m - self.contact_b) @ self.axis_b > APPROACH_OVERRUN_M
                    return over[0]
                over = [False]
                hit = self.move(self.contact_b + (APPROACH_OVERRUN_M + APPROACH_GOAL_EXTRA_M) * self.axis_b,
                                APPROACH_SLOW, until=contact_or_overrun)
                hit = hit and not over[0]
            if not hit:
                _, tcp_m, _ = self.node.fk(self.arm)
                raise Abort(f"no contact: real ball {((tcp_m - self.contact_b) @ self.axis_b) * 1000:+.1f} mm "
                            f"past the expected contact (contact geometry stale?)")
            _, tcp_c, _ = self.node.fk(self.arm)
            d_goal_c = (self.goal_tcp - self.start_b) @ self.axis_b
            result["contact_goal_depth_m"] = d_goal_c - START_GAP_M
            result["contact_ball_centre_base"] = tcp_c
            result["first_contact_point_base"] = tcp_c + BALL_RADIUS * self.axis_b
            result["first_contact_point_marker"] = xform(T_mb, tcp_c + BALL_RADIUS * self.axis_b)
            self.measured_contact = tcp_c
            self.contact_actual = tcp_c
            print(f"  contact at goal depth {result['contact_goal_depth_m'] * 1000:+.1f} mm vs stored")

            rec.phase = "load"
            I_contact = self.currents()          # joint currents at first touch (zero force)
            self._backoffs = []
            levels = []
            d, F_prev, d_prev, k_est = 0.0, 0.0, 0.0, None
            k_max = self.k_prior
            base = self.goal_tcp.copy()
            flat = 0
            ks = []
            while True:
                k_use = k_est if (k_est is not None and np.isfinite(k_est) and k_est > 0) else min(K_START_N_PER_M, self.k_prior)
                step = float(np.clip(LEVEL_DF_N / k_use, STEP_MIN_M, self.step_max))
                # Overshoot cap uses the STIFFEST k seen this episode: one flat level
                # (e.g. 72.7 -> 73.4 N over 1.3 mm) collapses k_est to ~0.6 N/mm and
                # would otherwise allow a 3 mm step (+13 N at the real ~4.5 N/mm).
                step = min(step, max(STEP_MIN_M, (self.f_abort - F_prev) * 0.5 / k_max))
                if d + step > self.press_max:
                    print("  press depth limit reached")
                    break
                d += step
                rec.level = len(levels)
                self.move(base + d * self.axis_b, self.load_speed)
                i0 = len(rec.rows)
                self.hold(self.hold_s, self.static_s)
                F = self.mean_force(i0)
                levels.append((d, F))
                k_level = (F - F_prev) / (d - d_prev) if d > d_prev else float("nan")
                if F - F_prev > 0.2 and d > d_prev:
                    k_est = (F - F_prev) / (d - d_prev)
                    k_max = max(k_max, k_est)
                ks.append(k_level)
                F_prev, d_prev = F, d
                print(f"  level {rec.level:2d}: depth {d * 1000:5.2f} mm  F {F:6.2f} N"
                      + (f"  k {k_est / 1000:.1f} N/mm" if k_est else "")
                      + f"  heat {100 * float(np.max(self.heat_frac())):.0f}%")
                why = None
                if F >= self.f_stop:
                    why = "stop force"
                # saturation: this level's stiffness fell below SAT_K_FRAC of the press's
                # median -- the arm stops pushing harder (current limit); stop now, one level
                # before the protection trips (Y: 1.7 -> 0.6 N/mm at ~70 N, then it tripped)
                elif len(ks) >= 3 and np.isfinite(ks[-1]) and ks[-1] < SAT_K_FRAC * float(np.nanmedian(ks[:-1])):
                    print(f"  stiffness fell to {ks[-1] / 1000:.1f} N/mm (median {np.nanmedian(ks[:-1]) / 1000:.1f}): "
                          f"arm saturating at {F:.1f} N -> stopping this press")
                    result["saturated"] = True
                    why = "saturated"
                # plateau: the arm is at its current limit -- pushing deeper only trips
                # the servo protection. Two levels in a row adding < PLATEAU_DF_N -> stop.
                elif len(levels) >= 2 and levels[-1][1] - levels[-2][1] < PLATEAU_DF_N:
                    flat += 1
                    if flat >= 2:
                        print(f"  force plateaued at {F:.1f} N (arm limit) -> stopping this press")
                        result["plateau"] = True
                        why = "plateau"
                else:
                    flat = 0
                # overload budget: stop loading before the servo protection trips
                if why is None and np.max(self.heat_frac()) >= HEAT_SOFT:
                    j = int(np.argmax(self.heat_frac()))
                    print(f"  J{j + 1} used {100 * self.heat_frac()[j]:.0f}% of its overload budget -> stopping this press")
                    result["heat_stop"] = True
                    why = "heat"
                if self.args.unload_steps and why != "heat":
                    self.backoff(base, levels, I_contact, i0, back_up=why is None)
                if why is not None:
                    break
            print(f"  reached {F_prev:.1f} N (stop {self.f_stop:.1f} N) -> back to start")
            if backoffs := getattr(self, "_backoffs", None):
                result["backoffs"] = backoffs
            result["levels"] = levels
            last = self._last_contact()
            if last is not None:
                result["last_contact_point_base"], result["last_contact_point_marker"], result["last_contact_F"] = last
                print(f"  contact point moved {np.linalg.norm(last[0] - result['first_contact_point_base']) * 1000:.1f} mm "
                      f"from first contact to {last[2]:.1f} N")
            result["result"] = "ok"
        except Abort as e:
            result["result"] = f"abort: {e}"
            print(f"\n  ABORT: {e}")
            rec.phase = "abort_retract"
            try:
                self._retract_safe()
            except Abort as e2:
                print(f"  retract interrupted ({e2}); goal held at last pose")
            rec.save(result)
            raise
        rec.phase = "retract"
        rec.level = -1
        self.move(self.start_b, RETRACT_SPEED)
        rec.phase = "post_tare"
        F1, _, _ = tare(self.node, seconds=TARE_S, strict=False)
        drift = float(abs(F1[self.sensor] - self.F0[self.sensor]))
        result["post_tare_drift_N"] = drift
        if drift > TARE_DRIFT_N:
            result["flag"] = "tare drift"
            print(f"  WARNING: tare drift {drift:.2f} N")
        rec.save(result)
        return result

    def _last_contact(self):
        """Contact point (ball surface along the axis) at the highest static
        load level: (base, marker, F), averaged over that level's static rows."""
        st = [r for r in self.rec.rows if r["phase"] == "load" and r["static"]]
        if not st:
            return None
        top = max(st, key=lambda r: abs(r[f"df{self.sensor}"]))["level"]
        rows = [r for r in st if r["level"] == top]
        cb = np.mean([r["_tcp"] for r in rows], axis=0) + BALL_RADIUS * self.axis_b
        cm = xform(self.T_mb_ep, cb)
        return cb, cm, float(np.mean([abs(r[f"df{self.sensor}"]) for r in rows]))

    def _retract_safe_to(self, target):
        """Straight line back to `target` at RETRACT_SPEED, no checks (abort path)."""
        p0 = self.goal_tcp.copy()
        n = max(1, int(np.linalg.norm(target - p0) / (RETRACT_SPEED * CTRL_DT)))
        for i in range(1, n + 1):
            self.send(p0 + (target - p0) * i / n)
            time.sleep(CTRL_DT)

    def _retract_safe(self):
        """Back off along the axis at RETRACT_SPEED, checks limited to stale
        data (the force limits are what triggered this)."""
        target = self.goal_tcp - 0.005 * self.axis_b
        d_back = (self.goal_tcp - self.start_b) @ self.axis_b
        if d_back > 0:
            target = self.start_b
        p0 = self.goal_tcp.copy()
        n = max(1, int(np.linalg.norm(target - p0) / (RETRACT_SPEED * CTRL_DT)))
        for i in range(1, n + 1):
            self.send(p0 + (target - p0) * i / n)
            time.sleep(CTRL_DT)


def run_episode(node, args):
    if not (args.allow_motion or args.dry_run):
        raise SystemExit("episode commands the robot: pass --allow-motion (or --dry-run to only plan)")
    key = f"{args.arm}:{args.dir}"
    contacts = load_contacts()
    wait_ready(node)
    if args.here:
        # Ball parked at the start: its surface START_GAP_M short of the pad,
        # so the contact estimate is START_GAP_M further along the push axis.
        T_mb0 = node.T_marker_base()
        T_site0, tcp0, _ = node.fk(args.arm)
        sensor, axis_m = DIRECTIONS[args.dir]
        contact0_m = xform(T_mb0, tcp0) + START_GAP_M * axis_m
        contacts[key] = dict(
            arm=args.arm, dir=args.dir, sensor=sensor, axis_marker=axis_m.tolist(),
            ball_centre_at_contact_marker=contact0_m.tolist(),
            site_quat_marker_xyzw=Rot.from_matrix(T_mb0[:3, :3] @ T_site0[:3, :3]).as_quat().tolist(),
            method="here", recorded=datetime.now().isoformat(timespec="seconds"))
        f = node.latest_force()[1]
        print(f"--here: start = current ball centre {fmt_v(tcp0)} (base_link), "
              f"contact expected {START_GAP_M * 1000:.0f} mm further along {args.dir}; "
              f"force now f0 {f[0]:+.1f} N, f1 {f[1]:+.1f} N")
    elif key not in contacts:
        raise SystemExit(f"no stored contact for {key}; run calibrate first (or use --here)")
    if not node.ik_client.wait_for_service(timeout_sec=3.0):
        raise SystemExit("/ik_shadow/solve_ee_pose not available (ros2 run ffw_collision_checker ffw_ik_shadow_solver)")
    ep = Episode(node, args, contacts[key])
    frozen = list(node.live_state.frozen_joints) if node.live_state else []
    if "lift_joint" not in frozen:
        print("WARNING: lift_joint is not frozen in the solver. Lock it (ik_solver_cli) for clean data.")

    print("Measuring marker pose...")
    _, _, T_mb = tare(node, seconds=args.pose_marker_s)
    ep.rebuild(T_mb)
    print(f"  contact (ball centre) base_link {fmt_v(ep.contact_b)}, start {fmt_v(ep.start_b)}")
    _, tcp_now, _ = node.fk(args.arm)
    print(f"  ball now {np.linalg.norm(tcp_now - ep.start_b) * 1000:.0f} mm from the start")

    chosen = []
    for name, R in ep.candidates():
        if any(Rot.from_matrix(R.T @ Rc).magnitude() < math.radians(10) for _, Rc in chosen):
            continue   # same orientation as one already chosen
        ok, info, _ = ep.check_candidate(R)
        print(f"  [{'OK ' if ok else '-- '}] {name}: {info}")
        if ok:
            chosen.append((name, R))
            if len(chosen) >= (args.orientations or 1):
                break
    if not chosen:
        raise SystemExit("no orientation solves start/contact/pressed from here; jog closer to the start and retry")
    if args.dry_run:
        print(f"\ndry run: would run {len(chosen)} orientation(s) x {args.reps} rep(s): "
              + ", ".join(n for n, _ in chosen))
        return

    ep.goal_tcp = None
    with KeyWatch() as kw:
        ep.keys = kw
        try:
            for oi, (oname, R) in enumerate(chosen):
                print(f"\nOrientation {oi}: {oname}. Keys during motion: SPACE/q abort, s stop after episode.")
                print("Press Enter to hand the arm to the script and move to the start (Ctrl-C to cancel)...")
                termios.tcsetattr(kw.fd, termios.TCSADRAIN, kw.old)
                input()
                tty.setcbreak(kw.fd)
                with node.lock:
                    T_now = node.achieved[args.arm][1]
                ep.R_goal = T_now[:3, :3]
                ep.R_goal_target = R
                ep.goal_tcp = xform(T_now, BALL_OFFSET_SITE)
                if ep.measured_contact is not None:
                    # refine with the contact measured in the previous episode
                    ep.refine_contact_depth()
                    print(f"  contact depth refined from last episode: {fmt_v(ep.contact_b)}")
                node.set_hold(True)
                time.sleep(0.3)
                ep.go_to_start()
                ep.R_goal = R
                for rep in range(args.reps):
                    tag = f"{args.arm}_{args.dir.replace('+', 'p').replace('-', 'm')}_o{oi}_r{rep}"
                    print(f"\nEpisode {tag}")
                    ep.run_one(tag, dict(mode="episode", arm=args.arm, dir=args.dir,
                                               orientation=oname, site_R_base=R, rep=rep,
                                               contact=contacts[key]))
                    if ep.stop_after:
                        return
        except Abort:
            print("Stopped after abort.")
        finally:
            node.set_hold(False)
            print("Released the arm to the SpaceMouse (external_hold off).")


SESSION_YAW_DEG = [0, 15, -15, 30, -30, 45, -45]     # about the push axis
SESSION_TILT_DEG = [10, 20]                           # cone tilt away from the stored orientation
SESSION_TILT_DIRS_DEG = [0, 90, 180, 270]             # direction of that tilt around the push axis


def session_candidates(ep):
    """Stored orientation, rotated about the push axis (yaw) and tilted
    (tilt axis perpendicular to the push axis, 4 directions)."""
    a = ep.axis_b / np.linalg.norm(ep.axis_b)
    p0 = np.cross(a, [0, 0, 1.0])
    if np.linalg.norm(p0) < 1e-3:
        p0 = np.cross(a, [1.0, 0, 0])
    p0 /= np.linalg.norm(p0)
    out = []
    for yaw in SESSION_YAW_DEG:
        Ry = Rot.from_rotvec(math.radians(yaw) * a)
        out.append((f"yaw{yaw:+d}", (Ry.as_matrix() @ ep.R_stored_b)))
        for tilt in SESSION_TILT_DEG:
            for td in SESSION_TILT_DIRS_DEG:
                ax = Rot.from_rotvec(math.radians(td) * a).apply(p0)
                Rt = Rot.from_rotvec(math.radians(tilt) * ax)
                out.append((f"yaw{yaw:+d}_tilt{tilt}@{td}", (Rt * Ry).as_matrix() @ ep.R_stored_b))
    return out


def most_varied(ok, k):
    """Farthest-point sampling on rotation distance; starts from the stored
    orientation (yaw+0) if it passed."""
    if not ok:
        return []
    names = [n for n, _ in ok]
    first = names.index("yaw+0") if "yaw+0" in names else 0
    chosen = [first]
    while len(chosen) < min(k, len(ok)):
        best, best_d = None, -1.0
        for i, (_, R) in enumerate(ok):
            if i in chosen:
                continue
            d = min(Rot.from_matrix(R.T @ ok[j][1]).magnitude() for j in chosen)
            if d > best_d:
                best, best_d = i, d
        chosen.append(best)
    return [ok[i] for i in chosen]


def pitch_deg(R):
    """EE pitch in base_link (extrinsic xyz rpy, the convention printed elsewhere)."""
    return float(Rot.from_matrix(R).as_euler("xyz", degrees=True)[1])


def roll_deg(R):
    """EE roll in base_link (extrinsic xyz rpy)."""
    return float(Rot.from_matrix(R).as_euler("xyz", degrees=True)[0])


def roll_limits(args):
    """(min, max) EE roll for the orientation search. -X default: right arm roll < 0,
    left arm roll > 0 (mirror) -- keeps the hand clear of the rig behind the pad."""
    lo, hi = args.min_roll_deg, args.max_roll_deg
    if args.dir == "-X" and lo is None and hi is None:
        return (None, 0.0) if args.arm == "right" else (0.0, None)
    return lo, hi


def roll_ok(R, lims):
    lo, hi = lims
    r = roll_deg(R)
    return (lo is None or r > lo) and (hi is None or r < hi)


def max_pitch(args):
    """Pitch ceiling for the orientation search: --max-pitch-deg, default 0 for +Z
    (hand under the pad pushing up: tool level or tilted up), none otherwise."""
    if args.max_pitch_deg is not None:
        return args.max_pitch_deg
    return 0.0 if args.dir == "+Z" else None


def run_pose(node, args, contacts, key, stamp_s, pose_k, T_mb, kw, mode):
    """At the current base pose: go to the stored start, search orientations on
    the shadow-solver pool, run the N most varied presses back to back.
    Returns the Episode (its stop_after flag), or None if the start is unreachable."""
    ep = Episode(node, args, contacts[key])
    ep.rebuild(T_mb)
    if args.dir == "-X":
        fkey = f"{args.arm}:+X"
        if fkey not in contacts:
            raise SystemExit(f"-X needs the pad's front face: probe {fkey} first")
        side = {"left": 1, "right": -1}[args.around_side or args.arm]
        ep.set_around(T_mb, contacts[fkey]["ball_centre_at_contact_marker"], side,
                      args.around_cm / 100.0, args.front_cm / 100.0)
    if ep.around is not None:
        dev = math.degrees(math.acos(np.clip(ep.R_stored_b[:, 0] @ ep.sideways_dir(), -1, 1)))
        if dev > args.sideways_tol_deg:
            print(f"  WARNING: stored orientation's tool axis is {dev:.0f} deg off sideways-inwards "
                  f"(> {args.sideways_tol_deg:.0f}); re-probe with the tool pointing sideways into the gap")
    rl = roll_limits(args)
    if rl != (None, None) and not roll_ok(ep.R_stored_b, rl):
        print(f"  WARNING: stored orientation roll {roll_deg(ep.R_stored_b):+.1f} deg is outside the roll limit "
              f"{rl}; re-probe with the hand rolled the safe way")
    pmax = max_pitch(args)
    if pmax is not None and pitch_deg(ep.R_stored_b) > pmax:
        print(f"  WARNING: stored orientation pitch {pitch_deg(ep.R_stored_b):+.1f} deg > {pmax:+.0f} deg "
              f"(it is only used to reach the start; presses use filtered orientations)")
    T_bm = T_inv(T_mb)
    print(f"  marker in base_link {fmt_v(T_bm[:3, 3])}, yaw {math.degrees(math.atan2(T_bm[1, 0], T_bm[0, 0])):+.2f} deg; "
          f"start {fmt_v(ep.start_b)}")
    def search():
        """Filter the candidate orientations (pitch / roll / sideways) and shadow-check
        them from the arm's current state; returns (ok list, chosen list)."""
        t_s = time.monotonic()
        cands = session_candidates(ep)
        pmax = max_pitch(args)
        if pmax is not None:
            n0 = len(cands)
            cands = [(nm, R) for nm, R in cands if pitch_deg(R) <= pmax]
            print(f"  pitch <= {pmax:+.0f} deg: {len(cands)}/{n0} candidates kept")
        rl = roll_limits(args)
        if rl != (None, None):
            n0 = len(cands)
            cands = [(nm, R) for nm, R in cands if roll_ok(R, rl)]
            print(f"  roll {'> %+.0f' % rl[0] if rl[0] is not None else ''}{' and ' if None not in rl else ''}"
                  f"{'< %+.0f' % rl[1] if rl[1] is not None else ''} deg: {len(cands)}/{n0} candidates kept")
        if ep.around is not None:
            inward = ep.sideways_dir()
            n0 = len(cands)
            cands = [(nm, R) for nm, R in cands
                     if math.degrees(math.acos(np.clip(R[:, 0] @ inward, -1, 1))) <= args.sideways_tol_deg]
            print(f"  tool axis within {args.sideways_tol_deg:.0f} deg of sideways-inwards: {len(cands)}/{n0} kept")
        results = ep.check_candidates_parallel(cands)
        ok = [(name, R) for name, R, good, _ in results if good]
        print(f"  search: {len(results)} candidates in {time.monotonic() - t_s:.1f} s")
        chosen = most_varied(ok, args.orientations or 5)
        if chosen:
            print(f"  {len(ok)} solvable -> running {len(chosen)} automatically: "
                  + ", ".join(n for n, _ in chosen))
        return ok, chosen

    if ep.around is not None:
        # seed the candidates on a VALID orientation: the probe orientation rotated
        # the least amount that points its tool axis exactly sideways-inwards
        x, t = ep.R_stored_b[:, 0], ep.sideways_dir()
        ax = np.cross(x, t)
        if np.linalg.norm(ax) > 1e-9:
            ang = math.atan2(np.linalg.norm(ax), x @ t)
            ep.R_stored_b = Rot.from_rotvec(ax / np.linalg.norm(ax) * ang).as_matrix() @ ep.R_stored_b
        # then roll it about its own (sideways) tool axis so its EE roll sits inside the
        # allowed range with margin (right arm -> -10 deg, left -> +10 deg by default)
        lo, hi = roll_limits(args)
        want = (hi - SEED_ROLL_MARGIN_DEG) if hi is not None else (lo + SEED_ROLL_MARGIN_DEG) if lo is not None else None
        if want is not None:
            best = min(np.radians(np.arange(-90, 91, 1)),
                       key=lambda ph: abs(roll_deg(ep.R_stored_b @ Rot.from_rotvec([ph, 0, 0]).as_matrix()) - want))
            ep.R_stored_b = ep.R_stored_b @ Rot.from_rotvec([best, 0, 0]).as_matrix()
        print(f"  -X seed: tool axis aligned sideways (roll {roll_deg(ep.R_stored_b):+.1f}, "
              f"pitch {pitch_deg(ep.R_stored_b):+.1f} deg)")
    if ep.around is None:
        # the stored (probe) orientation must reach the start; search once there
        res = ep.ik(ee_from_tcp(ep.start_b, ep.R_stored_b))
        dist = getattr(res, f"{args.arm}_dist_to_goal") if res else float("inf")
        if res is None or dist > GOTO_POS_TOL or res.min_collision_dist < IK_MIN_CLEARANCE:
            print(f"  start not reachable from here ({dist * 1000:.1f} mm)")
            return None
        first_R = ep.R_stored_b
        chosen = None
    else:
        # -X: search BEFORE moving (from the arm's current state); the probe
        # orientation is only the seed of the candidate set, never a gate
        print("  searching orientations (tool sideways, before going around)...")
        ep.search_iters = 0               # 0 = the solver's full 500: seeded from 20-30 cm away
        _, chosen = search()
        ep.search_iters = SEARCH_IK_ITERS
        if not chosen:
            print("  no orientation reaches the start from this base pose")
            return None
        first_R = chosen[0][1]
    ep.keys = kw
    try:
        with node.lock:
            T_now = node.achieved[args.arm][1]
        ep.R_goal = T_now[:3, :3]
        ep.R_goal_target = first_R
        ep.goal_tcp = xform(T_now, BALL_OFFSET_SITE)
        node.set_hold(True)
        time.sleep(0.3)
        ep.go_to_start(via_lift=AUTO_LIFT_M if mode == "auto" else 0.0)
        if chosen is None:
            print("  at the start; searching orientations...")
            _, chosen = search()
            if not chosen:
                print("  no solvable orientation from this base pose")
        for oi, (oname, R) in enumerate(chosen):
            if ep.measured_contact is not None:
                ep.refine_contact_depth()
            with node.lock:
                T_now = node.achieved[args.arm][1]
            ep.R_goal = T_now[:3, :3]
            ep.R_goal_target = R
            ep.goal_tcp = xform(T_now, BALL_OFFSET_SITE)
            ep.go_to_start()
            ep.R_goal = R
            tag = f"{args.arm}_{args.dir.replace('+', 'p').replace('-', 'm')}_s{stamp_s}_p{pose_k}_o{oi}"
            print(f"\n  Episode {tag} ({oname})  [SPACE/q abort, s stop after this]")
            ep.run_one(tag, dict(mode=mode, arm=args.arm, dir=args.dir, pose=pose_k,
                                 orientation=oname, site_R_base=R, contact=contacts[key],
                                 T_marker_base_pose=T_mb))
            if ep.stop_after:
                break
        if ep.around is not None:
            ep.leave_around()                 # back out in front of the rig before the base moves
        # auto: the arm stays at the start here. The next pose is pre-checked FROM this
        # (good) configuration, and lift_to_clearance() moves clear only after that, right
        # before the base drives -- pre-checking from the lowered clearance pose (left J2
        # pinned at 0 deg -> J5 folded to 78 deg) made every one-shot solve miss by ~34 mm.
    except Abort as e:
        print(f"  stopped this pose: {e}")
        if ep.around is not None:
            try:
                ep._retract_safe_to(ep.start_b)
                ep.leave_around()
            except Exception as e2:
                print(f"  could not back out around the pad ({e2}); arm left where it is")
        elif mode == "auto":
            try:
                ep._retract_safe_to(ep.start_b + ep.clear_dist * ep.clear_b)
            except Exception:
                pass
    finally:
        node.set_hold(False)
        print("  Released the arm to the SpaceMouse.")
    return ep


def _prep_rig(node, args):
    key = f"{args.arm}:{args.dir}"
    contacts = load_contacts()
    if key not in contacts:
        raise SystemExit(f"no stored contact for {key}; run probe first")
    wait_ready(node)
    if not node.ik_client.wait_for_service(timeout_sec=3.0):
        raise SystemExit("/ik_shadow/solve_ee_pose not available")
    node.start_shadow_pool(args.ik_workers)
    return key, contacts


def run_session(node, args):
    """Loop: operator moves the base -> Enter -> run_pose()."""
    if not args.allow_motion:
        raise SystemExit("session commands the robot: pass --allow-motion")
    key, contacts = _prep_rig(node, args)
    stamp_s = datetime.now().strftime("%H%M%S")
    pose_k = 0
    while True:
        cmd = input(f"\n[pose {pose_k}] Move the base, then Enter to run {args.orientations or 5} orientations "
                    f"(q + Enter quits)... ").strip().lower()
        if cmd == "q":
            return
        try:
            _, _, T_mb = tare(node, seconds=args.pose_marker_s)
        except Abort as e:
            print(f"  {e}; try again")
            continue
        with KeyWatch() as kw:
            ep = run_pose(node, args, contacts, key, stamp_s, pose_k, T_mb, kw, "session")
        if ep is None:
            print("  move the base and retry")
            continue
        if ep.stop_after:
            return
        pose_k += 1


# ---------------- auto: the script drives the base ----------------
AUTO_CLEAR_GAP_M = 0.10            # ball underside this far above the pad while the base moves
AUTO_LIFT_M = AUTO_CLEAR_GAP_M - START_GAP_M   # = lift above the start (the start is START_GAP_M above the pad)
AUTO_CLEAR_UP_M = 0.15             # --clear-dir up: straight up this far above the start
AUTO_CLEAR_DOWN_M = 0.10           # --clear-dir down: straight down this far below the start
BASE_V_MAX, BASE_W_MAX = 0.05, math.radians(10.0)
BASE_KP, BASE_KW = 0.8, 1.0
BASE_POS_TOL, BASE_YAW_TOL = 0.03, math.radians(3.0)   # loose: the pad start is re-measured on arrival
BASE_ROUNDS, BASE_SWITCH_PAUSE_S = 3, 0.3
BASE_TIMEOUT_S, BASE_DT = 40.0, 0.05
TAGS_MIN, TAGS_WINDOW_S, TAGS_OK_FRAC = 5, 2.0, 0.8
VIEW_MARGIN = 0.15                 # board centre must be this far inside the image (fraction)


def base_in_marker(node, wait_s=0.0):
    """(x, y, yaw) of base_link in marker_frame from the TF, or None if stale
    (retries for up to wait_s)."""
    t0 = time.monotonic()
    while True:
        T = node.T_marker_base()      # maps base_link coords -> marker coords = base pose in marker
        if T is not None:
            return T[0, 3], T[1, 3], math.atan2(T[1, 0], T[0, 0])
        if time.monotonic() - t0 >= wait_s:
            return None
        time.sleep(0.05)


def T_marker_base_from(x, y, yaw):
    """T_marker_base (maps base_link -> marker) for a planar base pose in marker."""
    T = np.eye(4)
    T[:3, :3] = Rot.from_euler("z", yaw).as_matrix()
    T[:2, 3] = [x, y]
    return T


def _base_err(node, target):
    """(ex, ey) in base_link and yaw error to `target`, or None if the marker is missing > 1 s."""
    cur = base_in_marker(node)
    if cur is None:
        node.stop_base()                  # hold still while the marker is missing
        cur = base_in_marker(node, wait_s=1.0)
        if cur is None:
            raise Abort("marker lost > 1 s while driving the base")
    x, y, yaw = cur
    ex_w, ey_w = target[0] - x, target[1] - y
    c, s_ = math.cos(yaw), math.sin(yaw)
    return c * ex_w + s_ * ey_w, -s_ * ex_w + c * ey_w, (target[2] - yaw + math.pi) % (2 * math.pi) - math.pi


def drive_base_to(node, target, kw):
    """Closed loop on the marker-frame base pose, ONE motion type at a time:
    rotate in place (wz only) -> stop -> translate (vx, vy only) -> stop; repeat
    while the heading drifted past tolerance. Raises Abort on marker loss,
    timeout or an abort key; always leaves the base commanded to zero."""
    t0 = time.monotonic()

    def check():
        if time.monotonic() - t0 > BASE_TIMEOUT_S:
            raise Abort("base did not reach the target pose in time")
        k = kw.pressed() if kw else None
        if k in (" ", "q"):
            raise Abort("operator key")

    def phase(kind):
        good_since = None
        while True:
            check()
            ex, ey, eyaw = _base_err(node, target)
            done = abs(eyaw) < BASE_YAW_TOL if kind == "rotate" else math.hypot(ex, ey) < BASE_POS_TOL
            if done:
                good_since = good_since or time.monotonic()
                if time.monotonic() - good_since > 0.3:
                    break
            else:
                good_since = None
            tw = node.Twist()
            if kind == "rotate":
                tw.angular.z = float(np.clip(BASE_KW * eyaw, -BASE_W_MAX, BASE_W_MAX))
            elif not done:
                v = np.array([ex, ey]) * BASE_KP
                n = np.linalg.norm(v)
                if n > BASE_V_MAX:
                    v *= BASE_V_MAX / n
                tw.linear.x, tw.linear.y = float(v[0]), float(v[1])
            node.base_pub.publish(tw)
            time.sleep(BASE_DT)
        node.stop_base()
        time.sleep(BASE_SWITCH_PAUSE_S)       # let the swerve modules re-steer

    try:
        for _ in range(BASE_ROUNDS):
            phase("rotate")
            phase("translate")
            ex, ey, eyaw = _base_err(node, target)
            if abs(eyaw) < BASE_YAW_TOL and math.hypot(ex, ey) < BASE_POS_TOL:
                return
        print(f"  base: stopped after {BASE_ROUNDS} rounds, {math.hypot(ex, ey) * 100:.1f} cm / "
              f"{math.degrees(eyaw):+.1f} deg from the target (accepted)")
    finally:
        node.stop_base()


def tags_ok(node, min_tags=TAGS_MIN):
    """True if >= TAGS_OK_FRAC of the AprilTag passes in the last window saw >= min_tags tags."""
    time.sleep(TAGS_WINDOW_S)
    now = time.monotonic()
    with node.lock:
        n = [k for t, k in node.tags if now - t <= TAGS_WINDOW_S]
    if len(n) < 3:
        return False, n
    return (sum(k >= min_tags for k in n) / len(n)) >= TAGS_OK_FRAC, n


def predict_pose(node, args, contact, target, cam):
    """Before driving: at base pose `target` (marker frame), is the pad start
    reachable (shadow solver) and is the board centre inside the camera image?"""
    T_bm_t = np.linalg.inv(T_marker_base_from(*target))     # marker coords -> base_link at the target
    axis_m = np.array(contact["axis_marker"])
    start_m = np.array(contact["ball_centre_at_contact_marker"]) - START_GAP_M * axis_m
    start_b = xform(T_bm_t, start_m)
    R_b = T_bm_t[:3, :3] @ Rot.from_quat(contact["site_quat_marker_xyzw"]).as_matrix()
    axis_b = T_bm_t[:3, :3] @ axis_m
    if getattr(args, "clear_dir", "away") == "up":
        clear_pt = start_b + AUTO_CLEAR_UP_M * np.array([0.0, 0.0, 1.0])
    elif getattr(args, "clear_dir", "away") == "down":
        clear_pt = start_b - AUTO_CLEAR_DOWN_M * np.array([0.0, 0.0, 1.0])
    else:
        clear_pt = start_b - AUTO_LIFT_M * axis_b
    for what, p in (("pad start", start_b), ("clearance point", clear_pt)):
        req = node.SolveEePose.Request()
        setattr(req, f"solve_{args.arm}", True)
        setattr(req, f"{args.arm}_target", pose_msg(p, R_b))
        req.max_iterations = 0     # full 500: the arm may be parked far from the pad (a 200-iteration solve failed every sample)
        fut = node.ik_client.call_async(req)
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < 5.0:
            time.sleep(0.005)
        r = fut.result() if fut.done() else None
        if r is None:
            return False, f"{what}: shadow solver timeout"
        dist = getattr(r, f"{args.arm}_dist_to_goal")
        if dist > GOTO_POS_TOL:
            return False, f"{what}: IK misses"
        if r.min_collision_dist < IK_MIN_CLEARANCE:
            return False, f"{what}: collision clearance"
    if cam is not None:
        T_base_cam, K, w, h, board_m = cam
        pb = xform(T_bm_t, board_m)
        pc = np.linalg.inv(T_base_cam) @ np.append(pb, 1.0)
        if pc[2] <= 0.05:
            return False, "board behind the camera"
        u = K[0, 0] * pc[0] / pc[2] + K[0, 2]
        v = K[1, 1] * pc[1] / pc[2] + K[1, 2]
        if not (VIEW_MARGIN * w < u < (1 - VIEW_MARGIN) * w and VIEW_MARGIN * h < v < (1 - VIEW_MARGIN) * h):
            return False, f"board off-camera (pixel {u:.0f},{v:.0f})"
    return True, "ok"


def lift_to_clearance(node, args, contact, kw):
    """Before any base move: if the controlled ball is lower than AUTO_CLEAR_GAP_M
    above the pad, lift it straight up (along -push axis) at its current x,y."""
    T_mb = node.T_marker_base()
    if T_mb is None:
        raise Abort("marker TF missing: cannot check arm clearance before moving the base")
    ep = Episode(node, args, contact)
    ep.rebuild(T_mb)
    _, tcp, _ = node.fk(args.arm)
    up = ep.clear_b
    # distance already cleared along the clearance direction, measured from the start
    have = (tcp - ep.start_b) @ up
    need = ep.clear_dist
    if have >= need - 0.01:
        return np.zeros(3)
    gap = need - have
    away = "down" if up[2] < -0.7 else "up" if up[2] > 0.7 else "back from the pad"
    print(f"  moving the ball {gap * 100:.0f} cm {away} to clear the pad before the base moves")
    ep.keys = kw
    with node.lock:
        T_now = node.achieved[args.arm][1]
    ep.R_goal = T_now[:3, :3]
    ep.goal_tcp = xform(T_now, BALL_OFFSET_SITE)
    node.set_hold(True)
    try:
        time.sleep(0.3)
        ep.move(tcp + gap * up, MOVE_SPEED)
        ep.hold(0.3, 0.0)
    finally:
        node.set_hold(False)
    return gap * up


def move_ball_by(node, args, contact, kw, vec):
    """Move the controlled ball by `vec` (base_link) -- used to undo the clearance
    move before re-sampling, so the next pre-check runs from the arm's good
    configuration instead of the lowered/raised clearance pose."""
    if np.linalg.norm(vec) < 1e-3:
        return
    ep = Episode(node, args, contact)
    T_mb = node.T_marker_base()
    if T_mb is not None:
        ep.rebuild(T_mb)
    ep.keys = kw
    with node.lock:
        T_now = node.achieved[args.arm][1]
    _, tcp, _ = node.fk(args.arm)
    ep.R_goal = T_now[:3, :3]
    ep.goal_tcp = xform(T_now, BALL_OFFSET_SITE)
    node.set_hold(True)
    try:
        time.sleep(0.3)
        ep.move(tcp + vec, MOVE_SPEED)
        ep.hold(0.3, 0.0)
    finally:
        node.set_hold(False)


def run_auto(node, args):
    """The script drives the base: N random poses around the current one
    (+-auto_xy, +-auto_yaw in the marker frame), each pre-checked for reach and
    camera view, verified by AprilTag count after arriving, then run_pose()."""
    if not (args.allow_motion or args.dry_run):
        raise SystemExit("auto drives the base and the arm: pass --allow-motion (or --dry-run)")
    if args.dir == "-X":
        raise SystemExit("-X reaches behind the pad: use `session` (you move the base), not auto")
    key, contacts = _prep_rig(node, args)
    contact = contacts[key]
    center = base_in_marker(node, wait_s=3.0)
    if center is None:
        raise SystemExit("marker TF not available")
    # camera view model: current head/camera pose (head stays put) + board centre in marker
    cam = None
    tf_cam = node.lookup(BASE_FRAME, "head_camera_frame")
    if tf_cam is not None and node.cam_K is not None and node.board_base is not None:
        T_mb = node.T_marker_base()
        board_m = xform(T_mb, node.board_base)
        K, w, h = node.cam_K
        cam = (tf_cam[0], K, w, h, board_m)
        ok_now, why = predict_pose(node, args, contact, center, cam)
        if "board" in why:
            print(f"  WARNING: camera view model disagrees with the current view ({why}); view pre-check disabled")
            cam = None
    else:
        print("  WARNING: no camera info / board pose: view pre-check disabled (tag check still runs)")
    rng = random.Random(args.seed)
    if args.dry_run:
        n_ok, reasons = 0, {}
        for _ in range(60):
            tgt = (center[0] + rng.uniform(-args.auto_xy, args.auto_xy),
                   center[1] + rng.uniform(-args.auto_xy, args.auto_xy),
                   center[2] + math.radians(rng.uniform(-args.auto_yaw, args.auto_yaw)))
            ok, why = predict_pose(node, args, contact, tgt, cam)
            n_ok += ok
            key_r = why.split(" (")[0]
            reasons[key_r] = reasons.get(key_r, []) + [round(math.degrees(tgt[2] - center[2]))]
        print(f"dry run: {n_ok}/60 random poses pass the pre-checks "
              f"(+-{args.auto_xy * 100:.0f} cm, +-{args.auto_yaw:.0f} deg)")
        for r, yaws in reasons.items():
            print(f"  {r:26s} {len(yaws):3d}  yaw offsets {sorted(yaws)}")
        return
    stamp_s = datetime.now().strftime("%H%M%S")
    print(f"\nAUTO: {args.poses} poses around base ({center[0] * 1000:.0f}, {center[1] * 1000:.0f}) mm, "
          f"yaw {math.degrees(center[2]):+.1f} deg in marker; +-{args.auto_xy * 100:.0f} cm, +-{args.auto_yaw:.0f} deg; "
          f"base <= {BASE_V_MAX * 100:.0f} cm/s, {math.degrees(BASE_W_MAX):.0f} deg/s. The BASE WILL MOVE.")
    if not args.yes:
        input("Clear the area around the base, then Enter to start (Ctrl-C cancels)...")
    done = 0
    with KeyWatch() as kw:
        try:
            while done < args.poses:
                # sample a pose that passes the pre-checks
                why_n = collections.Counter()
                for attempt in range(200):
                    tgt = (center[0] + rng.uniform(-args.auto_xy, args.auto_xy),
                           center[1] + rng.uniform(-args.auto_xy, args.auto_xy),
                           center[2] + math.radians(rng.uniform(-args.auto_yaw, args.auto_yaw)))
                    ok, why = predict_pose(node, args, contact, tgt, cam)
                    if ok:
                        break
                    why_n[why.split(" (")[0]] += 1
                else:
                    _, tcp_now, _ = node.fk(args.arm)
                    raise Abort("no reachable / visible pose in 200 samples -- rejections: "
                                + ", ".join(f"{k} x{v}" for k, v in why_n.most_common())
                                + f". Arm ball is at {fmt_v(tcp_now)} (base_link); if 'IK misses' dominates, "
                                  f"jog the arm near the pad start or move the base closer; "
                                  f"else reduce --auto-yaw / --auto-xy")
                print(f"\n[auto pose {done}/{args.poses}] driving to ({tgt[0] * 1000:.0f}, {tgt[1] * 1000:.0f}) mm, "
                      f"yaw {math.degrees(tgt[2]):+.1f} deg (sample {attempt + 1})")
                lifted = lift_to_clearance(node, args, contact, kw)
                drive_base_to(node, tgt, kw)
                ok, n = tags_ok(node, args.min_tags)
                if not ok:
                    print(f"  AprilTags {n}: under {args.min_tags} too often -> resampling")
                    move_ball_by(node, args, contact, kw, -lifted)   # back to the good configuration first
                    continue
                print(f"  arrived; AprilTags {n}")
                try:
                    _, _, T_mb = tare(node, seconds=args.pose_marker_s)
                except Abort as e:
                    print(f"  {e}; resampling")
                    move_ball_by(node, args, contact, kw, -lifted)
                    continue
                ep = run_pose(node, args, contacts, key, stamp_s, done, T_mb, kw, "auto")
                if ep is None:
                    print("  start not reachable after all -> resampling")
                    move_ball_by(node, args, contact, kw, -lifted)
                    continue
                done += 1
                if ep.stop_after:
                    break
        except Abort as e:
            print(f"AUTO stopped: {e}")
        finally:
            node.stop_base()
    print(f"AUTO done: {done} poses")


def run_goto(node, args):
    """Move the arm to the stored start pose (marker frame -> base_link via the
    live marker TF), shadow-checked first. Arm stays there, handed back to the
    SpaceMouse."""
    if not (args.allow_motion or args.dry_run):
        raise SystemExit("goto commands the robot: pass --allow-motion (or --dry-run)")
    key = f"{args.arm}:{args.dir}"
    contacts = load_contacts()
    if key not in contacts:
        raise SystemExit(f"no stored contact for {key} in {CONTACTS_FILE}")
    wait_ready(node)
    if not node.ik_client.wait_for_service(timeout_sec=3.0):
        raise SystemExit("/ik_shadow/solve_ee_pose not available")
    ep = Episode(node, args, contacts[key])
    _, _, T_mb = tare(node, seconds=args.pose_marker_s)
    ep.rebuild(T_mb)
    if args.gap_mm is not None:
        ep.start_b = ep.contact_b - (args.gap_mm / 1000.0) * ep.axis_b
    gap_m = START_GAP_M if args.gap_mm is None else args.gap_mm / 1000.0
    T_bm = T_inv(T_mb)
    print(f"marker in base_link {fmt_v(T_bm[:3, 3])}, yaw {math.degrees(math.atan2(T_bm[1, 0], T_bm[0, 0])):+.2f} deg")
    print(f"stored contact (marker) {fmt_v(np.array(contacts[key]['ball_centre_at_contact_marker']))}")
    print(f"start (ball centre, base_link) {fmt_v(ep.start_b)}  [{gap_m * 1000:.0f} mm before the pad contact]")
    _, tcp_now, _ = node.fk(args.arm)
    print(f"ball now {fmt_v(tcp_now)}, {np.linalg.norm(ep.start_b - tcp_now) * 1000:.0f} mm away")
    res = ep.ik(ee_from_tcp(ep.start_b, ep.R_stored_b))
    if res is None:
        raise SystemExit("shadow solver timeout")
    info = (f"{res.right_dist_to_goal * 1000 if args.arm == 'right' else res.left_dist_to_goal * 1000:.1f} mm, "
            f"clearance {res.min_collision_dist * 1000:.0f} mm")
    dist = res.right_dist_to_goal if args.arm == "right" else res.left_dist_to_goal
    if dist > GOTO_POS_TOL or res.min_collision_dist < IK_MIN_CLEARANCE:
        raise SystemExit(f"start pose not reachable from here ({info}); jog closer and retry")
    print(f"shadow solver: start reachable ({info})")
    if args.dry_run:
        print("dry run: nothing published.")
        return
    if not args.yes:
        input("Press Enter to move the arm to the start (Ctrl-C cancels)...")
    with node.lock:
        T_now = node.achieved[args.arm][1]
    ep.R_goal = T_now[:3, :3]
    ep.R_goal_target = ep.R_stored_b
    ep.goal_tcp = xform(T_now, BALL_OFFSET_SITE)
    node.set_hold(True)
    try:
        time.sleep(0.3)
        ep.go_to_start()
        _, tcp, _ = node.fk(args.arm)
        print(f"arrived: ball {fmt_v(tcp)}, {np.linalg.norm(tcp - ep.start_b) * 1000:.1f} mm from the start goal")
    finally:
        node.set_hold(False)
        print("Released the arm to the SpaceMouse (external_hold off).")


PROBE_SPEED = 0.002            # m/s: touch only (10 Hz force + 0.35 s gaps -> <= ~1 mm overshoot)
PROBE_MAX_TRAVEL_M = 0.060


def run_probe(node, args):
    """Re-capture the start: from where the operator parked the ball (a few cm
    before the pad), creep along --dir until the pad just registers contact,
    back off to START_GAP_M before it, and store that contact (marker frame,
    current orientation). The previous entry is kept as a backup key."""
    if not args.allow_motion:
        raise SystemExit("probe commands the robot: pass --allow-motion")
    key = f"{args.arm}:{args.dir}"
    sensor, axis_m = DIRECTIONS[args.dir]
    wait_ready(node)
    f = node.latest_force()[1]
    if abs(f[sensor]) > 1.0:
        raise SystemExit(f"sensor {sensor} already reads {f[sensor]:+.1f} N: park the ball clear of the pad first")
    T_site, tcp0, _ = node.fk(args.arm)
    pmax = max_pitch(args)
    if pmax is not None and pitch_deg(T_site[:3, :3]) > pmax:
        print(f"WARNING: hand pitch {pitch_deg(T_site[:3, :3]):+.1f} deg > {pmax:+.0f} deg; this orientation is "
              f"stored as the start orientation -- re-park with the tool level or tilted up for {args.dir}")
    placeholder = dict(sensor=sensor, axis_marker=axis_m.tolist(),
                       ball_centre_at_contact_marker=[0.0, 0.0, 0.0],
                       site_quat_marker_xyzw=[0.0, 0.0, 0.0, 1.0])
    ep = Episode(node, args, placeholder)
    F0, sig, T_mb = tare(node, seconds=args.marker_avg_s or TARE_S)
    ep.F0 = F0
    ep.T_mb, ep.T_bm = T_mb, T_inv(T_mb)
    ep.axis_b = ep.T_bm[:3, :3] @ axis_m
    thr = max(CONTACT_MIN_N, 5.0 * sig[sensor])
    any_channel = args.dir in ("+Y", "-Y")        # Y pad: channel not known yet -> watch both
    thr_all = np.maximum(CONTACT_MIN_N, 5.0 * sig)
    print(f"probing along {args.dir} at {PROBE_SPEED * 1000:.0f} mm/s from ball {fmt_v(tcp0)} "
          f"(max {PROBE_MAX_TRAVEL_M * 1000:.0f} mm, contact at {thr:.2f} N)")
    if not args.yes:
        input("Press Enter to start (Ctrl-C cancels)...")
    with node.lock:
        T_now = node.achieved[args.arm][1]
    ep.R_goal = T_now[:3, :3]
    ep.goal_tcp = xform(T_now, BALL_OFFSET_SITE)
    consec = [0, 0]
    hit_ch = [sensor]

    def contact(dF):
        _, tcp_m, _ = node.fk(args.arm)
        lead = (ep.goal_tcp - tcp_m) @ ep.axis_b
        if lead > APPROACH_BLOCKED_M:
            raise Abort(f"ball blocked: goal {lead * 1000:.0f} mm ahead of the real ball with no force "
                        f"(wrong load-cell channel, or touching the rig?)")
        chans = (0, 1) if any_channel else (sensor,)
        for ch in chans:
            t_ch = thr_all[ch] if any_channel else thr
            consec[ch] = consec[ch] + 1 if abs(dF[ch]) > t_ch else 0
            if consec[ch] >= CONTACT_CONSEC:
                hit_ch[0] = ch
                return True
        return False

    start_goal = tcp0.copy()        # where the operator parked the REAL ball
    ep.rec = Recorder(node, args.arm, session_dir(f"probe_{args.arm}_{args.dir.replace('+', 'p').replace('-', 'm')}"))
    ep.rec.axis_b = ep.axis_b
    ep.rec.F0 = F0
    ep.rec.phase = "settle"
    node.set_hold(True)
    try:
        time.sleep(0.3)
        e = ep.settle(start_goal)
        ep.rec.phase = "probe"   # learn the IK residual so the real ball descends straight
        print(f"  settled on the parked ball: {e * 1000:.1f} mm")
        hit = ep.move(start_goal + PROBE_MAX_TRAVEL_M * ep.axis_b, PROBE_SPEED, until=contact)
        _, tcp_c, _ = node.fk(args.arm)
        sensor = hit_ch[0]
        peak = abs(node.latest_force()[1][sensor] - F0[sensor])
        if any_channel:
            print(f"  contact seen on sensor {sensor} -> stored as this direction's load cell")
        if not hit:
            ep.move(start_goal, RETRACT_SPEED)
            raise SystemExit(f"no contact within {PROBE_MAX_TRAVEL_M * 1000:.0f} mm; back at the parked pose")
        # park 20 mm back from the STORED contact (operator's parked height / sideways
        # position + the touch depth) -- not from the touch point, which carries the
        # drift picked up on the way in (it made z creep up probe after probe)
        c_b_park = tcp0 + ((tcp_c - tcp0) @ ep.axis_b) * ep.axis_b
        off_at_touch = ep.goal_offset.copy()
        start_b = c_b_park - START_GAP_M * ep.axis_b
        ep.move(start_b, APPROACH_FAST)
        ep.hold(1.0, 0.0)
        _, tcp_s, _ = node.fk(args.arm)
    except Abort as e:
        print(f"ABORT: {e} -> back to the parked pose")
        ep._retract_safe_to(start_goal)
        raise
    finally:
        node.set_hold(False)
        print("Released the arm to the SpaceMouse (external_hold off).")
        if ep.rec is not None:
            ep.rec.save(dict(mode="probe", arm=args.arm, dir=args.dir, parked_ball_base=tcp0,
                             T_marker_base=T_mb, goal_offset_final=ep.goal_offset))
    # x,y from where the operator centred the ball (the measured ball drifts a
    # few mm sideways while creeping down: IK residual); height from the touch.
    c_b = tcp0 + ((tcp_c - tcp0) @ ep.axis_b) * ep.axis_b
    c_m = xform(T_mb, c_b)
    R_m = T_mb[:3, :3] @ ep.R_goal
    print(f"contact: touched at {fmt_v(tcp_c)} (base); stored ball centre base {fmt_v(c_b)}, "
          f"marker {fmt_v(c_m)}  (x,y as centred, force {peak:.1f} N at detection)")
    print(f"parked at the start: ball {fmt_v(tcp_s)}, {START_GAP_M * 1000:.0f} mm before contact")
    print(f"drift correction in use at the touch: {fmt_v(off_at_touch)} (cap {TRACK_MAX_OFFSET_M * 1000:.0f} mm); "
          f"real ball drift on the way in: {fmt_v((tcp_c - tcp0) - ((tcp_c - tcp0) @ ep.axis_b) * ep.axis_b)}")
    contacts = load_contacts()
    if args.no_store:
        if key in contacts:
            st = np.array(contacts[key]["ball_centre_at_contact_marker"])
            dz = (c_m - st) @ axis_m
            print(f"measure only (--no-store): contact vs stored along {args.dir}: {dz * 1000:+.1f} mm "
                  f"(+ = pad met later than stored); x,y here vs stored {fmt_v((c_m - st)[:2])}")
        return
    if key in contacts:
        contacts[f"{key}@backup_{datetime.now():%H%M%S}"] = contacts[key]
    contacts[key] = dict(
        arm=args.arm, dir=args.dir, sensor=sensor, axis_marker=axis_m.tolist(),
        ball_centre_at_contact_marker=c_m.tolist(),
        pad_point_marker=(c_m + BALL_RADIUS * axis_m).tolist(),
        site_quat_marker_xyzw=Rot.from_matrix(R_m).as_quat().tolist(),
        method="probe", probe_force_N=peak, T_marker_base=T_mb.tolist(),
        recorded=datetime.now().isoformat(timespec="seconds"))
    CONTACTS_FILE.write_text(json.dumps(contacts, indent=2))
    print(f"stored {key} -> {CONTACTS_FILE}" + (" (previous kept as backup)" if len(contacts) > 1 else ""))


def main():
    global IK_MIN_CLEARANCE
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", choices=["monitor", "calibrate", "episode", "goto", "probe", "session", "auto"])
    ap.add_argument("--arm", choices=list(ARMS), default="right")
    ap.add_argument("--dir", choices=list(DIRECTIONS), default="-X")
    ap.add_argument("--reps", type=int, default=3)
    ap.add_argument("--orientations", type=int, default=None, help="episode: default 1; session: default 5")
    ap.add_argument("--allow-motion", action="store_true")
    ap.add_argument("--unload-steps", action="store_true",
                    help="after each loading hold, back off to a lower force and hold there (zig-zag "
                         "unload), keeping every joint under 90%% of rated current; for K / friction fits")
    ap.add_argument("--dither-mm", type=float, default=None,
                    help="in contact, oscillate the goal +-this along the push axis during holds "
                         "(2 periods per static tail) so joints slip instead of sticking; default off")
    ap.add_argument("--yes", action="store_true", help="goto/probe: don't wait for Enter")
    ap.add_argument("--ik-workers", type=int, default=8, help="session/auto: parallel shadow solvers for the search")
    ap.add_argument("--poses", type=int, default=20, help="auto: number of base poses")
    ap.add_argument("--auto-xy", type=float, default=0.10, help="auto: +- base x/y around the start pose (m)")
    ap.add_argument("--auto-yaw", type=float, default=30.0, help="auto: +- base yaw around the start pose (deg)")
    ap.add_argument("--seed", type=int, default=None, help="auto: random seed")
    ap.add_argument("--marker-avg-s", type=float, default=None,
                    help="probe / each new base pose: average the marker pose this long (s); default 2, 8 for +Z")
    ap.add_argument("--ignore-sensor", type=int, action="append", choices=[0, 1], default=None,
                    help="leave this load-cell channel out of every check (repeatable); default: 1 (Z cell) for +-X")
    ap.add_argument("--around-side", choices=["left", "right"], default=None,
                    help="-X: go around the pad on the robot's left/right (default: the arm's own side)")
    ap.add_argument("--around-cm", type=float, default=15.0, help="-X: sideways clearance from the start (cm)")
    ap.add_argument("--sideways-tol-deg", type=float, default=20.0,
                    help="-X: tool axis must be within this of sideways-into-the-gap (deg)")
    ap.add_argument("--front-cm", type=float, default=5.0, help="-X: clearance in front of the pad's front face (cm)")
    ap.add_argument("--min-clearance-mm", type=float, default=None,
                    help=f"IK pre-checks: minimum robot self-collision clearance (default {IK_MIN_CLEARANCE * 1000:.0f} mm)")
    ap.add_argument("--clear-dir", choices=["away", "up", "down"], default=None,
                    help="clearance before base moves: 'away' from the pad, straight 'up' (15 cm) or 'down' "
                         "(10 cm); default for +-Y: up (right arm) / down (left arm)")
    ap.add_argument("--max-travel-mm", type=float, default=None,
                    help=f"abort if the real ball travels more than this past first contact (default {BALL_TRAVEL_MAX_M * 1000:.0f})")
    ap.add_argument("--press-max-mm", type=float, default=None,
                    help=f"deepest goal past contact while loading (default {PRESS_MAX_M * 1000:.0f})")
    ap.add_argument("--hold-s", type=float, default=None,
                    help=f"hold per staircase level (default {HOLD_S}; 0.6 for +-Y); the last 2/3 is 'static'")
    ap.add_argument("--step-max-mm", type=float, default=None,
                    help=f"largest staircase step (default {STEP_MAX_M * 1000:.0f}; 12 for +-Y)")
    ap.add_argument("--load-speed-mm-s", type=float, default=None,
                    help=f"goal speed between levels (default {LOAD_STEP_SPEED * 1000:.0f}; 20 for +-Y)")
    ap.add_argument("--k-prior-n-mm", type=float, default=None,
                    help=f"stiffness floor for the overshoot cap (default {K_PRIOR_N_PER_M / 1000:.0f} N/mm; 2.5 for +-Y)")
    ap.add_argument("--stop-n", type=float, default=None,
                    help="loading stops once a level passes this force (N); default 73.6, +Z: 45 right / 35 left "
                         "(abort = stop + 11.4 N)")
    ap.add_argument("--min-tags", type=int, default=None,
                    help="auto: AprilTags needed after arriving (>= in 80%% of passes); default 5, 3 for +Z")
    ap.add_argument("--marker-spread-mm", type=float, default=None,
                    help="allowed marker-pose spread during zeroing (default 2 mm); raise with few tags + longer averaging")
    ap.add_argument("--max-roll-deg", type=float, default=None,
                    help="session/auto: only orientations with EE roll (base_link rpy) < this; -X default: right arm 0")
    ap.add_argument("--min-roll-deg", type=float, default=None,
                    help="session/auto: only orientations with EE roll > this; -X default: left arm 0")
    ap.add_argument("--max-pitch-deg", type=float, default=None,
                    help="session/auto: only orientations with EE pitch (base_link rpy) <= this; default 0 for +Z")
    ap.add_argument("--gap-mm", type=float, default=None,
                    help=f"goto: ball-surface gap above the pad (default {START_GAP_M * 1000:.0f} mm)")
    ap.add_argument("--dry-run", action="store_true",
                    help="episode: compute contact + orientation search, publish nothing")
    ap.add_argument("--no-store", action="store_true", help="calibrate: don't offer to store the contact")
    ap.add_argument("--here", action="store_true",
                    help="episode: ball is parked at the start now (surface 20 mm short of the pad); "
                         "contact expected 20 mm further along --dir, current orientation first")
    args = ap.parse_args()
    if args.min_clearance_mm is not None:
        IK_MIN_CLEARANCE = args.min_clearance_mm / 1000.0
    if args.clear_dir is None:
        if args.dir in ("+Y", "-Y"):
            args.clear_dir = "down" if args.arm == "left" else "up"
        else:
            args.clear_dir = "away"
    if args.dir in ("+Y", "-Y"):
        # the Y pad is soft (~1.6 N/mm): 73.6 N needs ~46 mm of real travel
        if args.max_travel_mm is None:
            args.max_travel_mm = 60.0
        if args.press_max_mm is None:
            args.press_max_mm = 60.0
        # fewer, bigger, faster steps: the slow creep near the top tripped the current protection
        if args.step_max_mm is None:
            args.step_max_mm = 12.0
        if args.load_speed_mm_s is None:
            args.load_speed_mm_s = 20.0
        if args.hold_s is None:
            args.hold_s = 0.6
        if args.k_prior_n_mm is None:
            args.k_prior_n_mm = 2.5
    global IGNORED_SENSORS
    if args.ignore_sensor is None:
        if args.dir in ("+X", "-X"):
            args.ignore_sensor = [1]
        elif args.dir in ("+Y", "-Y") and args.mode != "probe":
            # the Y pad's channel was found by the probe; ignore the other one
            ent = load_contacts().get(f"{args.arm}:{args.dir}")
            args.ignore_sensor = [1 - ent["sensor"]] if ent else []
        else:
            args.ignore_sensor = []
    IGNORED_SENSORS = set(args.ignore_sensor)
    pushed = DIRECTIONS[args.dir][0]
    if args.dir in ("+Y", "-Y"):
        ent = load_contacts().get(f"{args.arm}:{args.dir}")
        pushed = ent["sensor"] if ent else None
    if pushed is not None and pushed in IGNORED_SENSORS:
        raise SystemExit(f"--ignore-sensor {pushed} is the pushed sensor for {args.dir}")
    if IGNORED_SENSORS:
        print(f"ignoring load-cell sensor(s) {sorted(IGNORED_SENSORS)} in all checks")
    if args.stop_n is None:
        # +Z (pushing up from underneath) trips the wrist stall protection sooner;
        # the left arm sooner still. +-Y: the arm tops out at ~70 N -> stop at 65.
        if args.dir == "+Z":
            args.stop_n = 35.0 if args.arm == "left" else 45.0
        elif args.dir in ("+Y", "-Y"):
            args.stop_n = 65.0
        else:
            args.stop_n = F_STOP_N
    # +Z: the arm under the pad hides most of the board (3-4 tags, 5-7 mm marker jitter)
    low_tag = args.dir == "+Z"
    if args.min_tags is None:
        args.min_tags = 3 if low_tag else TAGS_MIN
    if args.marker_spread_mm is None and low_tag:
        args.marker_spread_mm = 10.0
    if args.marker_avg_s is None and low_tag:
        args.marker_avg_s = 8.0
    args.pose_marker_s = args.marker_avg_s or 2.0
    global MARKER_SPREAD_SCALE
    if args.marker_spread_mm is not None:
        MARKER_SPREAD_SCALE = args.marker_spread_mm / (MARKER_SPREAD_M * 1000)

    import atexit

    def _term(signum, frame):
        raise KeyboardInterrupt          # run the normal finally: stop base, stop pool, release arm
    signal.signal(signal.SIGTERM, _term)
    signal.signal(signal.SIGHUP, _term)
    rclpy.init()
    node = ContactRig(allow_motion=(args.mode in ("episode", "goto", "probe", "session", "auto") and args.allow_motion and not args.dry_run),
                      arm=args.arm, want_ik=(args.mode in ("episode", "goto", "probe", "session", "auto")),
                      base_motion=(args.mode == "auto"))
    atexit.register(node.stop_shadow_pool)
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    tf_ex = SingleThreadedExecutor()
    tf_ex.add_node(node.tf_node)

    def spin(e):
        try:
            e.spin()
        except Exception:   # context shut down by Ctrl-C / exit
            pass
    threads = [threading.Thread(target=spin, args=(e,), daemon=True) for e in (ex, tf_ex)]
    for t in threads:
        t.start()
    try:
        {"monitor": run_monitor, "calibrate": run_calibrate, "episode": run_episode,
         "goto": run_goto, "probe": run_probe, "session": run_session, "auto": run_auto}[args.mode](node, args)
    except KeyboardInterrupt:
        print()
    except Abort as e:
        print(f"aborted: {e}")
    finally:
        if node.hold_active:
            node.set_hold(False)
        node.sample_cb = None
        node.stop_base()
        node.stop_shadow_pool()
        tf_ex.shutdown()
        ex.shutdown()
        for t in threads:
            t.join(timeout=1.0)
        node.tf_node.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
