#!/usr/bin/env python3
"""Named EE-pose snapshot logger.

Live readout of the left/right achieved EE pose (xyz + rpy) on /ik_solver/
achieved_ee_pose_l|r, redrawn in place so it never floods the screen.

The name field is always live - no Enter needed to start editing: type to
build the name, backspace to fix it. Press Enter to save the CURRENT pose
(captured at that Enter press) as one JSON object appended to the snapshot
file. The name is NOT cleared after a save - backspace over it to change it.
Empty name = auto 'snap_HHMMSS'. The 'last pose name' line updates after
every save as confirmation.
  Ctrl-C -> quit.

Each saved JSON object: {name, wall_time, saved_at, ee_l, ee_r, ee_l_marker,
ee_r_marker, joints}.
The EE entries carry xyz + quat + rpy (extrinsic-XYZ, protocol.py convention).
The "_marker" entries are the SAME pose re-expressed in --marker-frame (default
"marker_frame", the AprilTag board frame broadcast by ffw_odom's
marker_frame_broadcaster -- see ik_solver_cli.py's GLOBAL_LIMIT_FRAME) via a
live TF lookup at save time; null if that transform isn't available right now
(marker not visible / frame not being broadcast) -- fails open like
ik_solver_cli.py's own marker-frame capture, never blocks a save.
joints is the raw /joint_states float arrays (names/position/velocity), or
null when no joint-state publisher is up (sim-only mode).

    cd ~/robotis_ws && source install/setup.bash
    python3 src/ai_worker/ffw_collision_checker/scripts/ee_pose_logger.py
"""

import argparse
import json
import math
import os
import select
import shutil
import sys
import termios
import time
import tty

import rclpy
import tf2_ros
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState

EE_TOPIC_L = "/ik_solver/achieved_ee_pose_l"
EE_TOPIC_R = "/ik_solver/achieved_ee_pose_r"
JOINT_TOPIC = "/joint_states"

# After a handled Enter some terminals deliver a trailing \r/\n echo. That byte
# only ever arrives within a few ms of the press, so any \r/\n that shows up
# within ENTER_ECHO_WINDOW of the Enter we acted on is dropped as that press's
# echo. A later, deliberate Enter is never swallowed.
ENTER_ECHO_WINDOW = 0.12      # seconds


def quat_to_rpy(x, y, z, w):
    """Radians; same extrinsic-XYZ convention as ffw_zmqinterface/protocol.py."""
    roll = math.atan2(2.0 * (w * x - y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y + x * z))))
    yaw = math.atan2(2.0 * (w * z - x * y), 1.0 - 2.0 * (y * y + z * z))
    return (roll, pitch, yaw)


def quat_mul(q1, q2):
    """Hamilton product q1 (x)= q2, each an (x, y, z, w) tuple. Mirrors
    ik_solver_cli.py's _quat_mul."""
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def quat_to_rotmat(q):
    """3x3 rotation matrix (3 row tuples) from an (x, y, z, w) quaternion.
    Mirrors ik_solver_cli.py's _quat_to_rotmat."""
    x, y, z, w = q
    return (
        (1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
        (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
        (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)),
    )


def transform_pos_quat(transform, pos, quat):
    """Apply a geometry_msgs/TransformStamped to a (pos, quat) pair (quat as
    an (x, y, z, w) tuple). Hand-rolled to match ik_solver_cli.py's
    _transform_pose instead of pulling in tf2_geometry_msgs."""
    tt = transform.transform.translation
    tq = (transform.transform.rotation.x, transform.transform.rotation.y,
          transform.transform.rotation.z, transform.transform.rotation.w)
    R = quat_to_rotmat(tq)
    px, py, pz = pos
    out_pos = (
        tt.x + R[0][0] * px + R[0][1] * py + R[0][2] * pz,
        tt.y + R[1][0] * px + R[1][1] * py + R[1][2] * pz,
        tt.z + R[2][0] * px + R[2][1] * py + R[2][2] * pz,
    )
    out_quat = quat_mul(tq, quat)
    return out_pos, out_quat


def ros_stamp_sec(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class EEPoseLogger(Node):
    """Caches the newest message per topic, plus a TF buffer for the
    marker-frame lookup done at save time."""

    def __init__(self, marker_frame):
        super().__init__("ee_pose_logger")
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST,
                         durability=DurabilityPolicy.VOLATILE,
                         depth=1)
        self.marker_frame = marker_frame
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.latest = {"ee_l": None, "ee_r": None, "joints": None}
        self.sub_ee_l = self.create_subscription(PoseStamped, EE_TOPIC_L,
                                                 self._on_ee_l, qos)
        self.sub_ee_r = self.create_subscription(PoseStamped, EE_TOPIC_R,
                                                 self._on_ee_r, qos)
        self.sub_js = self.create_subscription(JointState, JOINT_TOPIC,
                                               self._on_joints, qos)

    def _on_ee_l(self, msg):
        self.latest["ee_l"] = msg

    def _on_ee_r(self, msg):
        self.latest["ee_r"] = msg

    def _on_joints(self, msg):
        self.latest["joints"] = msg

    def lookup_marker_transform(self, source_frame):
        """Single non-blocking TF lookup attempt (marker_frame <- source_frame),
        whatever is currently buffered. Returns the TransformStamped, or None
        if unavailable right now -- fail-open, mirrors ik_solver_cli.py's
        _lookup_profile_transform (deliberately no internal spin/retry)."""
        try:
            return self.tf_buffer.lookup_transform(
                self.marker_frame, source_frame, rclpy.time.Time())
        except tf2_ros.TransformException:
            return None


def ee_to_dict(msg):
    if msg is None:
        return None
    p, q = msg.pose.position, msg.pose.orientation
    r, pi, y = quat_to_rpy(q.x, q.y, q.z, q.w)
    return {
        "stamp": round(ros_stamp_sec(msg), 6),
        "frame": msg.header.frame_id,
        "pos": [round(p.x, 6), round(p.y, 6), round(p.z, 6)],
        "quat": [round(q.x, 6), round(q.y, 6), round(q.z, 6), round(q.w, 6)],
        "rpy_rad": [round(r, 6), round(pi, 6), round(y, 6)],
        "rpy_deg": [round(math.degrees(r), 3), round(math.degrees(pi), 3),
                    round(math.degrees(y), 3)],
    }


def ee_to_marker_dict(msg, node):
    """Same shape as ee_to_dict(), but the pose re-expressed in
    node.marker_frame via a live TF lookup from msg's OWN frame_id. Returns
    None if there's no achieved pose yet, or if the transform isn't available
    right now (marker not visible) -- fail-open, never raises."""
    if msg is None:
        return None
    t = node.lookup_marker_transform(msg.header.frame_id)
    if t is None:
        return None
    p, q = msg.pose.position, msg.pose.orientation
    out_pos, out_quat = transform_pos_quat(
        t, (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
    r, pi, y = quat_to_rpy(*out_quat)
    return {
        "stamp": round(ros_stamp_sec(msg), 6),
        "frame": node.marker_frame,
        "pos": [round(v, 6) for v in out_pos],
        "quat": [round(v, 6) for v in out_quat],
        "rpy_rad": [round(r, 6), round(pi, 6), round(y, 6)],
        "rpy_deg": [round(math.degrees(r), 3), round(math.degrees(pi), 3),
                    round(math.degrees(y), 3)],
    }


def joints_to_dict(msg):
    if msg is None:
        return None
    return {
        "stamp": round(ros_stamp_sec(msg), 6),
        "names": list(msg.name),
        "position": [round(float(v), 6) for v in msg.position],
        "velocity": ([round(float(v), 6) for v in msg.velocity]
                     if msg.velocity else None),
    }


class Terminal:
    """Raw-mode stdin + in-place redraw of a screen region.

    Raw mode disables output post-processing, so a plain '\\n' moves the cursor
    down WITHOUT returning to column 0 (that was the flood bug). Every newline
    here is '\\r\\n'. Each redraw returns to the region's top line, erases to
    the end of the screen, and rewrites — the region self-corrects even if its
    height changes and never scrolls the terminal.
    """

    def __init__(self):
        self.fd = sys.stdin.fileno()
        self.saved_attrs = termios.tcgetattr(self.fd)
        self.is_tty = sys.stdin.isatty() and sys.stdout.isatty()
        self.last_height = 0

    def __enter__(self):
        if self.is_tty:
            tty.setraw(self.fd)
            sys.stdout.write("\033[?25l")   # hide cursor
            sys.stdout.flush()
        return self

    def __exit__(self, *exc):
        if self.is_tty:
            sys.stdout.write("\033[?25h")   # restore cursor
            sys.stdout.flush()
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.saved_attrs)

    def render(self, lines):
        """Rewrite the given logical lines in place as one screen region."""
        if not self.is_tty:
            return
        width = shutil.get_terminal_size((80, 24)).columns
        phys = []
        for ln in lines:
            for i in range(0, len(ln), width):
                phys.append(ln[i:i + width])
        out = []
        if self.last_height:
            out.append(f"\033[{self.last_height}A")  # up to region top
        out.append("\r\033[J")                       # column 0, clear below
        for p in phys:
            out.append(p + "\r\n")                   # col-0 after every line
        sys.stdout.write("".join(out))
        sys.stdout.flush()
        self.last_height = len(phys)


def fmt_ee(label, d):
    """One short xyz+rpy line. d is an ee_to_dict() result or None."""
    if d is None:
        return f"{label}   (no pose msg yet)"
    p, r = d["pos"], d["rpy_deg"]
    return (f"{label}  x={p[0]:+.4f} y={p[1]:+.4f} z={p[2]:+.4f}   "
            f"roll={r[0]:+6.1f} pitch={r[1]:+6.1f} yaw={r[2]:+6.1f}")


def fmt_marker(label, d, marker_frame, have_msg):
    """One short xyz+rpy line for the marker-frame pose, or a visible
    'tracking lost' notice (mirrors ik_solver_cli.py's wording) when the TF
    lookup failed -- so you notice a bad capture BEFORE pressing Enter."""
    if d is not None:
        p, r = d["pos"], d["rpy_deg"]
        return (f"{label}* x={p[0]:+.4f} y={p[1]:+.4f} z={p[2]:+.4f}   "
                f"roll={r[0]:+6.1f} pitch={r[1]:+6.1f} yaw={r[2]:+6.1f}"
                f"  [{marker_frame}]")
    if not have_msg:
        return f"{label}*  (no pose msg yet)"
    return f"{label}*  (tracking lost -- no transform into '{marker_frame}')"


def main():
    ap = argparse.ArgumentParser(description="Named EE-pose snapshot logger")
    ap.add_argument("--out-dir", default="./ee_logs",
                    help="directory for the snapshot file (default ./ee_logs)")
    ap.add_argument("--snap-file", default="ee_pose_snapshots.jsonl",
                    help="snapshot file name inside --out-dir")
    ap.add_argument("--marker-frame", default="marker_frame",
                    help="TF frame each snapshot is also captured in "
                         "(default 'marker_frame', the AprilTag board frame "
                         "-- see ik_solver_cli.py's GLOBAL_LIMIT_FRAME)")
    args = ap.parse_args()

    rclpy.init()
    node = EEPoseLogger(args.marker_frame)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    os.makedirs(args.out_dir, exist_ok=True)
    snap_path = os.path.join(args.out_dir, args.snap_file)
    fh = open(snap_path, "a", buffering=1)     # line-buffered: survives Ctrl+C

    # The name field is always live: you type straight into it and Enter
    # saves the current pose. The buffer is kept after a save so you can
    # backspace to clear or edit the previous name.
    name_buf = ""
    last_name = None          # name of the most recently saved pose
    n_saved = 0
    last_redraw = 0.0
    dirty = False             # a keystroke was handled -> redraw right now
    last_enter = 0.0          # time of the last Enter acted on; any \r/\n
                              # within ENTER_ECHO_WINDOW of it is an echo

    print("Type a name (backspace to edit);  Enter = save this pose  "
          "Ctrl-C = quit\n"
          f"snapshots -> {snap_path}\n")

    def live_ee_l():
        return ee_to_dict(node.latest["ee_l"])

    def live_ee_r():
        return ee_to_dict(node.latest["ee_r"])

    def live_ee_l_marker():
        return ee_to_marker_dict(node.latest["ee_l"], node)

    def live_ee_r_marker():
        return ee_to_marker_dict(node.latest["ee_r"], node)

    def save():
        """Capture + write one snapshot: the pose (native AND marker-frame)
        is whatever is newest/available at the Enter press. The buffer is
        deliberately left intact so the next pose is named by backspacing
        over the previous name."""
        nonlocal last_name, n_saved
        host = time.time()
        name = name_buf.strip() or time.strftime("snap_%H%M%S")
        obj = {
            "name": name,
            "wall_time": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(host)),
            "saved_at": round(host, 6),
            "ee_l": live_ee_l(),
            "ee_r": live_ee_r(),
            "ee_l_marker": live_ee_l_marker(),
            "ee_r_marker": live_ee_r_marker(),
            "joints": joints_to_dict(node.latest["joints"]),
        }
        fh.write(json.dumps(obj) + "\n")
        last_name = name
        n_saved += 1

    try:
        with Terminal() as term:
            time.sleep(0.3)     # let the first pose messages arrive
            while rclpy.ok():
                executor.spin_once(timeout_sec=0.01)
                now = time.time()

                if term.is_tty:
                    rd, _, _ = select.select([sys.stdin], [], [], 0.0)
                    if rd:
                        for c in os.read(term.fd, 64).decode(errors="ignore"):
                            if c in ("\r", "\n"):
                                # Raw-mode Enter arrives as \r. A \r/\n within
                                # ENTER_ECHO_WINDOW of the Enter just acted on is
                                # that press's trailing echo -> drop it.
                                if time.time() - last_enter < ENTER_ECHO_WINDOW:
                                    continue
                                last_enter = time.time()
                                save()            # capture pose at THIS Enter press
                                dirty = True
                                continue
                            if c in ("\x7f", "\b"):    # backspace edits the name
                                name_buf = name_buf[:-1]
                                dirty = True
                            elif c == "\x03":          # raw mode hands Ctrl-C over
                                raise KeyboardInterrupt  # as a byte, not a signal
                            elif c.isprintable():
                                name_buf += c            # every printable key is
                                dirty = True             # part of the live name
                            # Esc / stray control bytes are ignored, so an
                            # accidental arrow key can't quit or wipe the name.

                # Redraw the live pose ~20 Hz, and immediately after any
                # keystroke so typing the name feels instant.
                if term.is_tty and (dirty or now - last_redraw >= 0.05):
                    last_redraw = now
                    dirty = False
                    lines = [fmt_ee("L", live_ee_l()),
                             fmt_ee("R", live_ee_r()),
                             fmt_marker("L", live_ee_l_marker(), node.marker_frame,
                                        node.latest["ee_l"] is not None),
                             fmt_marker("R", live_ee_r_marker(), node.marker_frame,
                                        node.latest["ee_r"] is not None),
                             f"  name: {name_buf}█",
                             "  last pose name: " + (last_name or "(none yet)")]
                    term.render(lines)
    except KeyboardInterrupt:
        pass
    finally:
        fh.close()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        print(f"\nsaved {n_saved} snapshot(s) -> {snap_path}")


if __name__ == "__main__":
    main()
