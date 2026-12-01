#!/usr/bin/env python3
"""Whole-trajectory EE pose recorder -- same interaction style as
ee_pose_logger.py, but each "capture" is a whole episode instead of one pose.

State machine (raw terminal, live redraw, exactly like ee_pose_logger.py):

    IDLE       Enter -> start recording (buffer reset)
    RECORDING  Enter -> stop, go to NAMING
               c     -> cancel: discard the buffer, back to IDLE
    NAMING     type a name (live, backspace to edit)
               Enter -> write the buffered episode to file, back to IDLE
               c     -> cancel: discard the buffer, back to IDLE
    (any state) Ctrl-C -> quit (unsaved buffer, if any, is discarded)

So: Enter starts, Enter finishes and drops you into naming, Enter again
registers the name and writes the file, c cancels (recording or naming)
without touching disk, and after a save/cancel it just waits for Enter to
record the next episode -- repeat for as many takes as you want in one run.

Each row (one per tick at --rate-hz while RECORDING) has the IDENTICAL shape
as an ee_pose_logger.py snapshot: ee_l/ee_r (achieved pose, native frame) and
ee_l_marker/ee_r_marker (same pose re-expressed in --marker-frame via live
TF, null if the marker isn't visible at that tick), plus joints. Reuses
ee_pose_logger.py's node/Terminal/helpers directly (same directory, plain
import) rather than duplicating them.

Saved file: --out-dir/ee_trajectory_<name>_<HHMMSS>.jsonl, one JSON object
per line: {idx, t, wall_time, ee_l, ee_r, ee_l_marker, ee_r_marker, joints}.
"t" is seconds since that episode's recording started.

    cd ~/robotis_ws && source install/setup.bash
    python3 src/ai_worker/ffw_collision_checker/scripts/record_ee_trajectory.py
"""

import argparse
import json
import os
import select
import sys
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ee_pose_logger import (  # noqa: E402
    EEPoseLogger, Terminal, ee_to_dict, ee_to_marker_dict, joints_to_dict,
    ENTER_ECHO_WINDOW,
)

IDLE, RECORDING, NAMING = "idle", "recording", "naming"


def build_row(idx, t0, node):
    ee_l_msg, ee_r_msg = node.latest["ee_l"], node.latest["ee_r"]
    now = time.time()
    return {
        "idx": idx,
        "t": round(now - t0, 6),
        "wall_time": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(now)),
        "ee_l": ee_to_dict(ee_l_msg),
        "ee_r": ee_to_dict(ee_r_msg),
        "ee_l_marker": ee_to_marker_dict(ee_l_msg, node),
        "ee_r_marker": ee_to_marker_dict(ee_r_msg, node),
        "joints": joints_to_dict(node.latest["joints"]),
    }


def main():
    ap = argparse.ArgumentParser(description="Whole-episode EE trajectory recorder")
    ap.add_argument("--out-dir", default="./ee_logs",
                    help="directory episodes are saved into (default ./ee_logs)")
    ap.add_argument("--marker-frame", default="marker_frame",
                    help="TF frame each tick is also captured in "
                         "(default 'marker_frame' -- see ik_solver_cli.py's "
                         "GLOBAL_LIMIT_FRAME)")
    ap.add_argument("--fps", type=int, choices=(15, 30), default=30,
                    help="recording rate while RECORDING: 15 or 30 fps (default 30)")
    args = ap.parse_args()

    rclpy.init()
    node = EEPoseLogger(args.marker_frame)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    os.makedirs(args.out_dir, exist_ok=True)
    dt = 1.0 / args.fps

    print("Enter = start recording   Ctrl-C = quit\n"
          f"recording at {args.fps} fps -> {args.out_dir}/\n")

    state = IDLE
    buf = []            # rows accumulated during RECORDING
    t0 = None           # episode start time (RECORDING)
    last_row_t = 0.0
    name_buf = ""
    last_saved = None
    n_episodes = 0
    last_redraw = 0.0
    dirty = True
    last_enter = 0.0

    def start_recording():
        nonlocal state, buf, t0, last_row_t
        state = RECORDING
        buf = []
        t0 = time.time()
        last_row_t = 0.0

    def stop_recording():
        nonlocal state, name_buf
        state = NAMING
        name_buf = ""

    def cancel(discarded_from):
        nonlocal state, buf
        n = len(buf)
        buf = []
        state = IDLE
        print(f"\ncancelled ({discarded_from}) -- discarded {n} row(s).")

    def save():
        nonlocal state, buf, last_saved, n_episodes
        name = name_buf.strip() or time.strftime("ep_%H%M%S")
        fname = f"ee_trajectory_{name}_{time.strftime('%H%M%S')}.jsonl"
        path = os.path.join(args.out_dir, fname)
        with open(path, "w") as f:
            for row in buf:
                f.write(json.dumps(row) + "\n")
        n_episodes += 1
        last_saved = (name, len(buf), path)
        print(f"\nsaved {len(buf)} row(s) -> {path}")
        buf = []
        state = IDLE

    try:
        with Terminal() as term:
            time.sleep(0.3)   # let the first pose messages arrive
            while rclpy.ok():
                executor.spin_once(timeout_sec=0.01)
                now = time.time()

                if state == RECORDING and now - last_row_t >= dt:
                    if node.latest["ee_l"] is not None or node.latest["ee_r"] is not None:
                        buf.append(build_row(len(buf), t0, node))
                        last_row_t = now
                        dirty = True

                if term.is_tty:
                    rd, _, _ = select.select([sys.stdin], [], [], 0.0)
                    if rd:
                        for c in os.read(term.fd, 64).decode(errors="ignore"):
                            if c in ("\r", "\n"):
                                if time.time() - last_enter < ENTER_ECHO_WINDOW:
                                    continue
                                last_enter = time.time()
                                if state == IDLE:
                                    start_recording()
                                elif state == RECORDING:
                                    stop_recording()
                                elif state == NAMING:
                                    save()
                                dirty = True
                                continue
                            if c == "c" and state in (RECORDING, NAMING):
                                cancel(state)
                                dirty = True
                            elif state == NAMING and c in ("\x7f", "\b"):
                                name_buf = name_buf[:-1]
                                dirty = True
                            elif c == "\x03":
                                raise KeyboardInterrupt
                            elif state == NAMING and c.isprintable():
                                name_buf += c
                                dirty = True

                if term.is_tty and (dirty or now - last_redraw >= 0.05):
                    last_redraw = now
                    dirty = False
                    lines = []
                    if state == IDLE:
                        lines.append("[IDLE]  Enter = start recording")
                    elif state == RECORDING:
                        elapsed = now - t0
                        lines.append(f"[RECORDING]  rows={len(buf)}  t={elapsed:5.1f}s   "
                                     "Enter = stop   c = cancel")
                    elif state == NAMING:
                        lines.append(f"[NAMING]  {len(buf)} row(s) captured   "
                                     "Enter = save   c = cancel")
                        lines.append(f"  name: {name_buf}█")
                    if last_saved is not None:
                        name, nrows, path = last_saved
                        lines.append(f"  last saved: '{name}' ({nrows} rows) -> {path}")
                    lines.append(f"  episodes saved this session: {n_episodes}")
                    term.render(lines)
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        if buf:
            print(f"\n(discarded {len(buf)} unsaved row(s) from an in-progress episode)")
        print(f"\n{n_episodes} episode(s) saved this session.")


if __name__ == "__main__":
    main()
