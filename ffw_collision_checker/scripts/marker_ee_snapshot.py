#!/usr/bin/env python3
"""Passive snapshot logger: marker transform + EE poses on every Enter.

Each Enter appends one JSON line to --out (default
recordings/marker_ee_snapshots.jsonl). Type a label first if you want one
(empty = snap_HHMMSS). Publishes nothing.

Per snapshot:
  marker_tf    TF base_link -> marker_frame (the 2D marker EKF; what the rig
               scripts use): T_marker_base and T_base_marker, with age.
  marker_3d    /oakd/marker_frame_baselink_pose (full 3D, ENU-corrected,
               T_marker_base) as T_marker_base and T_base_marker.
  board_raw    /head_camera/marker_board_pose (raw detection, T_base_board, not ENU).
  ee.<arm>     ball centre (= IK gripper site), both as measured-joint FK and as
               the solver's achieved pose. Each is given in base_link and in
               marker_frame via the TF: pos, quat xyzw, rpy (deg).
  force        /loadcell/force [f0, f1] (N).
  joints       /joint_states name -> position.

  .venv/bin/python marker_ee_snapshot.py [--out FILE]
"""
import argparse
import json
import threading
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation as Rot

from contact_force_episodes import (
    ARMS, BASE_FRAME, MARKER_FRAME, RECORD_ROOT, ContactRig, T_inv, fmt_v, pose_to_T)


def T_dict(T):
    r = Rot.from_matrix(T[:3, :3])
    return dict(pos=T[:3, 3].tolist(), quat_xyzw=r.as_quat().tolist(),
                rpy_deg=r.as_euler("xyz", degrees=True).tolist())


class Snap(ContactRig):
    def __init__(self):
        super().__init__()
        self.marker_3d = None
        self.board_raw = None
        # best-effort QoS matches both reliable and best-effort publishers
        self.create_subscription(PoseWithCovarianceStamped, "/oakd/marker_frame_baselink_pose",
                                 self._on_3d, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, "/head_camera/marker_board_pose", self._on_board,
                                 qos_profile_sensor_data)

    def _on_3d(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.marker_3d = (time.monotonic(), pose_to_T([p.x, p.y, p.z], [q.x, q.y, q.z, q.w]))

    def _on_board(self, m):
        p, q = m.pose.position, m.pose.orientation
        self.board_raw = (time.monotonic(), pose_to_T([p.x, p.y, p.z], [q.x, q.y, q.z, q.w]))

    def snapshot(self, label):
        now = time.monotonic()
        snap = dict(label=label, saved_at=datetime.now().isoformat(timespec="milliseconds"))
        r = self.lookup(MARKER_FRAME, BASE_FRAME)
        T_mb = r[0] if r else None
        snap["marker_tf"] = (dict(T_marker_base=T_dict(r[0]), T_base_marker=T_dict(T_inv(r[0])),
                                  age_s=r[1]) if r else None)
        for key, v in (("marker_3d", self.marker_3d), ("board_raw", self.board_raw)):
            if v is None:
                snap[key] = None
            elif key == "marker_3d":
                snap[key] = dict(T_marker_base=T_dict(v[1]), T_base_marker=T_dict(T_inv(v[1])), age_s=now - v[0])
            else:
                snap[key] = dict(T_base_board=T_dict(v[1]), age_s=now - v[0])
        snap["ee"] = {}
        js = self.latest_js()
        for arm in ARMS:
            e = {}
            fk = self.fk(arm) if js else None
            with self.lock:
                ach = self.achieved.get(arm)
            for src, T in (("measured", fk[0] if fk else None), ("solver", ach[1] if ach else None)):
                if T is None:
                    continue
                e[src] = dict(base=T_dict(T), marker=T_dict(T_mb @ T) if T_mb is not None else None)
            snap["ee"][arm] = e
        f = self.latest_force()
        snap["force"] = f[1].tolist() if f else None
        snap["joints"] = {n: v[0] for n, v in js[1].items()} if js else None
        return snap


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default=str(RECORD_ROOT / "marker_ee_snapshots.jsonl"))
    args = ap.parse_args()
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)

    rclpy.init()
    node = Snap()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    tf_ex = SingleThreadedExecutor()
    tf_ex.add_node(node.tf_node)

    def spin(e):
        try:
            e.spin()
        except Exception:
            pass
    threads = [threading.Thread(target=spin, args=(e,), daemon=True) for e in (ex, tf_ex)]
    for t in threads:
        t.start()
    # DDS discovery takes ~3 s before /joint_states and the marker TF arrive
    t0 = time.monotonic()
    while time.monotonic() - t0 < 10.0 and not (
            node.latest_js() and node.latest_force() and node.T_marker_base() is not None
            and node.marker_3d and len(node.achieved) == len(ARMS)):
        time.sleep(0.1)
    print(f"inputs: joints={node.latest_js() is not None} force={node.latest_force() is not None} "
          f"marker_tf={node.T_marker_base() is not None} marker_3d={node.marker_3d is not None} "
          f"board_raw={node.board_raw is not None} solver={sorted(node.achieved)}")
    print(f"Saving to {out}. Type an optional label, then Enter to snapshot. Ctrl-C quits.")
    n = 0
    try:
        while True:
            label = input(f"[{n}] label> ").strip() or f"snap_{datetime.now():%H%M%S}"
            s = node.snapshot(label)
            with open(out, "a") as fh:
                fh.write(json.dumps(s) + "\n")
            n += 1
            tf = s["marker_tf"]
            print(f"  saved '{label}'")
            print("  marker TF: " + (f"marker in base {fmt_v(np.array(tf['T_base_marker']['pos']))} "
                                     f"yaw {tf['T_base_marker']['rpy_deg'][2]:+.2f} deg (age {tf['age_s']:.2f}s)"
                                     if tf else "MISSING"))
            m3 = s["marker_3d"]
            print("  marker 3D: " + (f"marker in base {fmt_v(np.array(m3['T_base_marker']['pos']))} "
                                     f"rpy {np.round(m3['T_base_marker']['rpy_deg'], 2).tolist()} deg (age {m3['age_s']:.2f}s)"
                                     if m3 else "MISSING"))
            for arm, e in s["ee"].items():
                m = e.get("measured")
                if m:
                    print(f"  {arm:5s} ball base {fmt_v(np.array(m['base']['pos']))}"
                          + (f"  marker {fmt_v(np.array(m['marker']['pos']))}" if m["marker"] else ""))
    except (KeyboardInterrupt, EOFError):
        print(f"\n{n} snapshot(s) in {out}")
    finally:
        tf_ex.shutdown()
        ex.shutdown()
        for t in threads:
            t.join(timeout=1.0)
        node.tf_node.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
