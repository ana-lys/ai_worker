#!/usr/bin/env python3
"""Passive camera-calibration recorder: 1 s of raw data every time you hit Enter.

Move the head and/or drive the base between snapshots. The board must stay
where it is (flat on the table). Optionally rest the right ball on the pad
for some snapshots: that adds a hand-eye constraint. Publishes nothing.

Per Enter it records a --window (default 1.0 s) of:
  cam_board     every /head_camera/marker_board_pose_camera_frame (T_camera_board) + stamp
  base_cam      every /head_camera_tf (T_baselink_camera: URDF head chain + static
                camera_calibration_link -> head_camera_frame correction) + stamp
  board_base    every /head_camera/marker_board_pose (T_baselink_board, composed)
  marker_3d     every /oakd/marker_frame_baselink_pose (T_marker_base, ENU-corrected)
  marker_tf     TF base_link -> marker_frame (2D EKF), sampled at 20 Hz
  num_tags      every /head_camera/apriltag_telemetry tag count
  joints        every /joint_states (all joints incl. head_joint1/2, lift) + stamp
  static_calib  TF camera_calibration_link -> head_camera_frame (current correction)
  ee            right/left ball centre (measured FK, base_link), window mean
  force         /loadcell/force window mean

Outputs (in --out-dir, default recordings/camera_calib_<date>/):
  snapshots.jsonl   one object per Enter (everything above, all samples)
  rows.csv          ffw_depthai camera_calib_lib CSV_HEADER rows (one per camera
                    detection, paired with the latest /head_camera_tf), so
                    solve_camera_mount_correction.py can run on it. That solver
                    assumes the board is FIXED IN BASE_LINK, so only feed it
                    snapshots taken without moving the base.

  .venv/bin/python camera_calib_snapshots.py [--window 1.0] [--out-dir DIR]
"""
import argparse
import csv
import json
import re
import threading
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String

from contact_force_episodes import ARMS, BASE_FRAME, MARKER_FRAME, RECORD_ROOT, ContactRig

NUM_TAGS_RE = re.compile(r'num_tags["\s:=]+(\d+)')
CSV_HEADER = [   # == ffw_depthai/scripts/camera_calib_lib.py CSV_HEADER
    't', 'head_joint1', 'head_joint2',
    'cam_x', 'cam_y', 'cam_z', 'cam_qw', 'cam_qx', 'cam_qy', 'cam_qz',
    'cam2brd_x', 'cam2brd_y', 'cam2brd_z',
    'cam2brd_qw', 'cam2brd_qx', 'cam2brd_qy', 'cam2brd_qz',
    'brd_base_x', 'brd_base_y', 'brd_base_z',
    'brd_base_qw', 'brd_base_qx', 'brd_base_qy', 'brd_base_qz',
]


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def pose_list(p, q):
    """[x, y, z, qx, qy, qz, qw]"""
    return [p.x, p.y, p.z, q.x, q.y, q.z, q.w]


class CalibRec(ContactRig):
    def __init__(self):
        super().__init__()
        self.buf = None                 # dict of lists while a window is open
        self.buf_lock = threading.Lock()
        self.last_base_cam = None
        self.last_board_base = None
        be = qos_profile_sensor_data
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseStamped, "/head_camera/marker_board_pose_camera_frame", self._on_cam_board, be)
        self.create_subscription(TransformStamped, "/head_camera_tf", self._on_base_cam, latched)
        self.create_subscription(PoseStamped, "/head_camera/marker_board_pose", self._on_board_base, be)
        self.create_subscription(PoseWithCovarianceStamped, "/oakd/marker_frame_baselink_pose", self._on_m3d, be)
        self.create_subscription(String, "/head_camera/apriltag_telemetry", self._on_tel, be)
        self.seen = dict(cam_board=0, base_cam=0, marker_3d=0, telemetry=0)

    def _add(self, key, item):
        with self.buf_lock:
            if self.buf is not None:
                self.buf[key].append(item)

    def _on_cam_board(self, m):
        self.seen["cam_board"] += 1
        self._add("cam_board", dict(t=stamp(m.header), frame=m.header.frame_id,
                                    pose=pose_list(m.pose.position, m.pose.orientation),
                                    base_cam=self.last_base_cam, board_base=self.last_board_base))

    def _on_base_cam(self, m):
        self.seen["base_cam"] += 1
        tr, q = m.transform.translation, m.transform.rotation
        self.last_base_cam = dict(t=stamp(m.header), pose=[tr.x, tr.y, tr.z, q.x, q.y, q.z, q.w])
        self._add("base_cam", self.last_base_cam)

    def _on_board_base(self, m):
        self.last_board_base = dict(t=stamp(m.header), pose=pose_list(m.pose.position, m.pose.orientation))
        self._add("board_base", self.last_board_base)

    def _on_m3d(self, m):
        self.seen["marker_3d"] += 1
        self._add("marker_3d", dict(t=stamp(m.header), pose=pose_list(m.pose.pose.position, m.pose.pose.orientation)))

    def _on_tel(self, m):
        self.seen["telemetry"] += 1
        g = NUM_TAGS_RE.search(m.data)
        self._add("num_tags", int(g.group(1)) if g else m.data[:200])

    def _on_js(self, msg):
        super()._on_js(msg)
        self._add("joints", dict(t=stamp(msg.header), pos=dict(zip(msg.name, map(float, msg.position)))))

    def tf_pose(self, target, source):
        r = self.lookup(target, source)
        if r is None:
            return None
        T = r[0]
        from scipy.spatial.transform import Rotation as Rot
        return dict(pose=T[:3, 3].tolist() + Rot.from_matrix(T[:3, :3]).as_quat().tolist(), age_s=r[1])

    def record(self, label, window):
        with self.buf_lock:
            self.buf = {k: [] for k in ("cam_board", "base_cam", "board_base", "marker_3d",
                                        "num_tags", "joints")}
        tf_samples, ee_samples, f_samples = [], {a: [] for a in ARMS}, []
        t0 = time.monotonic()
        while time.monotonic() - t0 < window:
            tfp = self.tf_pose(MARKER_FRAME, BASE_FRAME)
            if tfp:
                tf_samples.append(tfp)
            for a in ARMS:
                fk = self.fk(a)
                if fk:
                    ee_samples[a].append(fk[1])
            f = self.latest_force()
            if f:
                f_samples.append(f[1])
            time.sleep(0.05)
        with self.buf_lock:
            buf, self.buf = self.buf, None
        snap = dict(label=label, saved_at=datetime.now().isoformat(timespec="milliseconds"),
                    window_s=window, **buf, marker_tf=tf_samples,
                    static_calib=self.tf_pose("camera_calibration_link", "head_camera_frame"),
                    ee={a: (np.mean(v, axis=0).tolist() if v else None) for a, v in ee_samples.items()},
                    force=(np.mean(f_samples, axis=0).tolist() if f_samples else None))
        return snap


def csv_rows(snap):
    """camera_calib_lib rows: one per camera detection that has a /head_camera_tf."""
    rows = []
    last_js = snap["joints"][-1]["pos"] if snap["joints"] else {}
    for d in snap["cam_board"]:
        bc = d["base_cam"]
        if bc is None:
            continue
        # head joints nearest in time to this detection
        js = min(snap["joints"], key=lambda j: abs(j["t"] - d["t"]))["pos"] if snap["joints"] else last_js
        x, y, z, qx, qy, qz, qw = bc["pose"]
        cx, cy, cz, cqx, cqy, cqz, cqw = d["pose"]
        bb = d["board_base"]["pose"] if d["board_base"] else [float("nan")] * 7
        rows.append([round(d["t"], 4), js.get("head_joint1", float("nan")), js.get("head_joint2", float("nan")),
                     x, y, z, qw, qx, qy, qz, cx, cy, cz, cqw, cqx, cqy, cqz,
                     bb[0], bb[1], bb[2], bb[6], bb[3], bb[4], bb[5]])
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--window", type=float, default=1.0, help="seconds recorded per Enter")
    ap.add_argument("--out-dir", default=str(RECORD_ROOT / f"camera_calib_{datetime.now():%Y%m%d}"))
    args = ap.parse_args()
    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    jsonl, csv_path = out / "snapshots.jsonl", out / "rows.csv"
    new_csv = not csv_path.exists()

    rclpy.init()
    node = CalibRec()
    ex = MultiThreadedExecutor(num_threads=4)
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
    t0 = time.monotonic()      # DDS discovery takes a few seconds
    while time.monotonic() - t0 < 10.0 and not (node.latest_js() and node.seen["cam_board"]
                                                 and node.seen["base_cam"] and node.T_marker_base() is not None):
        time.sleep(0.1)
    print(f"inputs: joints={node.latest_js() is not None} cam_board={node.seen['cam_board']} "
          f"head_camera_tf={node.seen['base_cam']} marker_3d={node.seen['marker_3d']} "
          f"telemetry={node.seen['telemetry']} marker_tf={node.T_marker_base() is not None}")
    print(f"Saving to {out}/. Move head/base, keep still, then Enter ({args.window:.1f} s window). "
          f"Optional label first. Ctrl-C quits.")
    n = 0
    try:
        with open(csv_path, "a", newline="") as fh:
            w = csv.writer(fh)
            if new_csv:
                w.writerow(CSV_HEADER)
            while True:
                label = input(f"[{n}] label> ").strip() or f"snap_{datetime.now():%H%M%S}"
                snap = node.record(label, args.window)
                with open(jsonl, "a") as jf:
                    jf.write(json.dumps(snap) + "\n")
                rows = csv_rows(snap)
                w.writerows(rows)
                fh.flush()
                n += 1
                js = snap["joints"][-1]["pos"] if snap["joints"] else {}
                tags = [x for x in snap["num_tags"] if isinstance(x, int)]
                print(f"  saved '{label}': {len(snap['cam_board'])} detections"
                      + (f" (tags {min(tags)}-{max(tags)})" if tags else "")
                      + f", {len(snap['joints'])} joint samples, head ({js.get('head_joint1', float('nan')):+.3f}, "
                      f"{js.get('head_joint2', float('nan')):+.3f}) rad, {len(rows)} csv rows"
                      + ("" if snap["cam_board"] else "   <-- NO BOARD DETECTION in this window"))
    except (KeyboardInterrupt, EOFError):
        print(f"\n{n} snapshot(s) -> {jsonl}\n               {csv_path}")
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
