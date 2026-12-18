#!/usr/bin/env python3
"""Dummy SMTM detector for testing the teleop viewer's live parts (smtm_parts_live.hpp) without the camera stack.
Writes results to /dev/shm/<name>_out in the smmt_live_bundle shm_io.py OutWriter format (header f64 [seq, odd while
writing; length], then JSON), at --hz:

  fake_detections.py snapshot.json            replay the snapshot's result as is (the example: examples/snap_00)
  fake_detections.py snapshot.json --wobble   same, the male connector swinging +-2 cm along the camera x axis
  fake_detections.py --synthetic              no snapshot: a male + two females in front of the camera (pseudo data)
  options: --name smmt_live_cam0  --hz 15  --seconds 0 (= forever)  --drop F2 (leave keys out: they must vanish)
           --male-back 0.05 (male pulled back 5 cm from where it is, e.g. out of the female, to test the aiming rods)
numpy only."""
import argparse, json, math, os, time
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("snapshot", nargs="?")
ap.add_argument("--name", default="smmt_live_cam0")
ap.add_argument("--hz", type=float, default=15.0)
ap.add_argument("--seconds", type=float, default=0.0)
ap.add_argument("--wobble", action="store_true")
ap.add_argument("--synthetic", action="store_true")
ap.add_argument("--drop", default="")
ap.add_argument("--male-back", type=float, default=0.0, help="m: move the male back along its forward axis (CAD +z)")
a = ap.parse_args()


class OutWriter:   # = shm_io.OutWriter
    SIZE = 1 << 16
    def __init__(s, name):
        path = f"/dev/shm/{name}_out"
        with open(path, "wb") as f: f.truncate(16 + s.SIZE)
        s.m = np.memmap(path, np.uint8, "r+"); s.hdr = s.m[:16].view(np.float64); s.seq = 0
    def write(s, obj):
        b = json.dumps(obj).encode()[:s.SIZE]; s.seq += 1; s.hdr[0] = 2 * s.seq - 1
        s.m[16:16 + len(b)] = np.frombuffer(b, np.uint8); s.hdr[1] = len(b); s.hdr[0] = 2 * s.seq


def qmul(a, b):   # xyzw
    ax, ay, az, aw = a; bx, by, bz, bw = b
    return [aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz]


if a.synthetic:
    # camera frame: x right, y down, z forward. Parts ~16 cm ahead; female plug face toward the camera.
    q_f = [math.sin(math.pi / 4), 0, 0, math.cos(math.pi / 4)]   # 90 deg about camera x
    base = {"cam": {"male": [0.0, 0.0, 0.15] + qmul([0, 0, math.sin(-math.pi / 4), math.cos(-math.pi / 4)], q_f),
                    "female/F1": [0.05, -0.04, 0.20] + q_f, "female/F2": [0.05, 0.04, 0.20] + q_f}}
    for f in ("F1", "F2"):   # latch: the detector reports it at the base's latch pivot (same rotation here)
        base["cam"][f"latch/{f}"] = base["cam"][f"female/{f}"][:]
    base["status"] = {"note": "synthetic"}
else:
    base = json.load(open(a.snapshot))["result"]

w = OutWriter(a.name); t0 = time.time(); n = 0
print(f"writing /dev/shm/{a.name}_out at {a.hz:g} Hz: keys {sorted(base['cam'])}" + (f", dropping {a.drop}" if a.drop else ""), flush=True)
while not a.seconds or time.time() - t0 < a.seconds:
    r = json.loads(json.dumps(base)); t = time.time() - t0
    if a.male_back:
        x, y, z, qx, qy, qz, qw = r["cam"]["male"]
        # CAD +z of the male in the camera frame = third column of its rotation
        zc = (2 * (qx * qz + qw * qy), 2 * (qy * qz - qw * qx), 1 - 2 * (qx * qx + qy * qy))
        r["cam"]["male"][:3] = [x + a.male_back * zc[0], y + a.male_back * zc[1], z + a.male_back * zc[2]]
        r.pop("mujoco", None)
    if a.wobble:
        r["cam"]["male"][0] += 0.02 * math.sin(2 * math.pi * 0.25 * t)
        r.pop("mujoco", None)   # world poses no longer consistent
    for k in [k for fr in ("cam", "mujoco") if fr in r for k in r[fr] if a.drop and a.drop in k]:
        for fr in ("cam", "mujoco"):
            r.get(fr, {}).pop(k, None)
    r["stamp_ns"] = time.time_ns(); r["frame"] = n
    w.write(r); n += 1
    time.sleep(1.0 / a.hz)
print(f"wrote {n} results", flush=True)
