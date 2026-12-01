#!/usr/bin/env python3
"""GUI scrubber for a recorded EE trajectory -- backtrack and pick keyframes.

Loads a JSONL file produced by record_ee_trajectory.py (or ee_pose_logger.py's
snapshot file works too, one row per line, same schema). Shows the right- or
left-arm marker-frame position trace in 3D with a slider to scrub through the
recording tick by tick; the current pose (native + marker-frame) is read out
live. Press Enter (or the "Mark keyframe" button) to save the CURRENTLY
SCRUBBED row as a keyframe -- not the live robot, this is offline analysis of
an already-recorded file.

Each keyframe is written in the EXACT same object shape as an ee_pose_logger.py
snapshot ({name, wall_time, saved_at, ee_l, ee_r, ee_l_marker, ee_r_marker,
joints}, plus source_file/source_idx/source_t provenance) -- so a downstream
"build FSM waypoints from keyframes" step never needs to know whether a
keyframe was hand-captured live or picked from a recorded trajectory here.
Keyframes are held in memory and the WHOLE output file is rewritten on every
mark/undo (cheap at keyframe-list sizes), so undo is a real undo, not a
stray leftover line in an append-only file.

Controls:
  Slider              scrub to any tick
  Left/Right arrow    step scrub by 1 tick
  Shift+Left/Right    step scrub by 10 ticks
  L / R radio         which arm's trace + readout is shown
  name box + Enter    mark the current tick as a keyframe with that name
  u                   undo the last marked keyframe

    python3 src/ai_worker/ffw_collision_checker/scripts/ee_trajectory_gui.py \\
        ee_logs/ee_trajectory_20260913_120000.jsonl
"""

import argparse
import json
import os

import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401 (registers 3d projection)
from matplotlib.widgets import Slider, Button, TextBox, RadioButtons


def load_rows(path):
    rows = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if line:
                rows.append(json.loads(line))
    if not rows:
        raise SystemExit(f"{path}: no rows found")
    return rows


def marker_xyz(rows, arm):
    """(N,3) array, NaN rows where that tick had no marker-frame transform."""
    key = f"ee_{arm}_marker"
    out = np.full((len(rows), 3), np.nan)
    for i, row in enumerate(rows):
        d = row.get(key)
        if d is not None:
            out[i] = d["pos"]
    return out


def fmt_pose_block(row, arm):
    """Multi-line native + marker-frame readout for one arm at one row."""
    lines = [f"-- arm {arm.upper()} --"]
    for tag, key in (("native", f"ee_{arm}"), ("marker", f"ee_{arm}_marker")):
        d = row.get(key)
        if d is None:
            lines.append(f"{tag:>6}: (unavailable)")
            continue
        p, r = d["pos"], d["rpy_deg"]
        lines.append(f"{tag:>6}: x={p[0]:+.4f} y={p[1]:+.4f} z={p[2]:+.4f}  "
                      f"[{d['frame']}]")
        lines.append(f"        roll={r[0]:+6.1f} pitch={r[1]:+6.1f} yaw={r[2]:+6.1f}")
    return "\n".join(lines)


def make_keyframe(row, name, source_file):
    kf = {
        "name": name,
        "wall_time": row.get("wall_time"),
        "saved_at": row.get("t"),
        "source_file": source_file,
        "source_idx": row.get("idx"),
        "ee_l": row.get("ee_l"),
        "ee_r": row.get("ee_r"),
        "ee_l_marker": row.get("ee_l_marker"),
        "ee_r_marker": row.get("ee_r_marker"),
        "joints": row.get("joints"),
    }
    return kf


def write_keyframes(path, keyframes):
    with open(path, "w") as f:
        for kf in keyframes:
            f.write(json.dumps(kf) + "\n")


def main():
    ap = argparse.ArgumentParser(description="Scrub a recorded EE trajectory and pick keyframes")
    ap.add_argument("traj_file", help="JSONL trajectory file to load")
    ap.add_argument("--out-file", default=None,
                    help="keyframes output file "
                         "(default: <traj_file without ext>_keyframes.jsonl)")
    ap.add_argument("--arm", choices=["l", "r"], default="r",
                    help="initially selected arm (default r)")
    args = ap.parse_args()

    rows = load_rows(args.traj_file)
    n = len(rows)
    t = np.array([row.get("t", i) for i, row in enumerate(rows)])
    xyz = {arm: marker_xyz(rows, arm) for arm in ("l", "r")}

    out_path = args.out_file or (os.path.splitext(args.traj_file)[0] + "_keyframes.jsonl")
    keyframes = []   # in-memory; file is rewritten in full on every change
    state = {"arm": args.arm, "idx": 0}

    fig = plt.figure(figsize=(13, 7))
    fig.canvas.manager.set_window_title(f"EE trajectory -- {args.traj_file}")
    ax3d = fig.add_axes([0.04, 0.22, 0.55, 0.72], projection="3d")
    ax_info = fig.add_axes([0.62, 0.22, 0.35, 0.72])
    ax_info.axis("off")

    def path_for(arm):
        p = xyz[arm]
        if np.all(np.isnan(p)):
            return None
        return p

    p0 = path_for(state["arm"])
    (line,) = ax3d.plot([], [], [], "-", color="tab:blue", linewidth=1.2, label="path")
    if p0 is not None:
        line.set_data_3d(p0[:, 0], p0[:, 1], p0[:, 2])
        ax3d.set_xlim(np.nanmin(p0[:, 0]), np.nanmax(p0[:, 0]))
        ax3d.set_ylim(np.nanmin(p0[:, 1]), np.nanmax(p0[:, 1]))
        ax3d.set_zlim(np.nanmin(p0[:, 2]), np.nanmax(p0[:, 2]))
    ax3d.set_xlabel("x"); ax3d.set_ylabel("y"); ax3d.set_zlabel("z")

    cursor = ax3d.scatter([], [], [], color="tab:orange", s=60, depthshade=False,
                          label="scrub position")
    kf_scatter = ax3d.scatter([], [], [], color="tab:red", s=80, marker="*",
                              depthshade=False, label="keyframes")
    ax3d.legend(loc="upper left", fontsize=8)

    info_text = ax_info.text(0.0, 1.0, "", va="top", ha="left", family="monospace",
                             fontsize=9, transform=ax_info.transAxes)

    ax_slider = fig.add_axes([0.08, 0.11, 0.5, 0.03])
    slider = Slider(ax_slider, "tick", 0, max(n - 1, 1), valinit=0, valstep=1)

    ax_radio = fig.add_axes([0.62, 0.02, 0.08, 0.12])
    radio = RadioButtons(ax_radio, ("L", "R"), active=(0 if state["arm"] == "l" else 1))

    ax_name = fig.add_axes([0.72, 0.05, 0.15, 0.05])
    name_box = TextBox(ax_name, "name  ", initial=f"kf_{len(keyframes):03d}")

    ax_mark = fig.add_axes([0.88, 0.05, 0.09, 0.05])
    mark_btn = Button(ax_mark, "Mark [Enter]")

    ax_undo = fig.add_axes([0.88, 0.11, 0.09, 0.05])
    undo_btn = Button(ax_undo, "Undo [u]")

    def refresh_kf_scatter():
        if not keyframes:
            kf_scatter._offsets3d = ([], [], [])
            return
        pts = []
        for kf in keyframes:
            d = kf.get(f"ee_{state['arm']}_marker")
            if d is not None:
                pts.append(d["pos"])
        if pts:
            pts = np.array(pts)
            kf_scatter._offsets3d = (pts[:, 0], pts[:, 1], pts[:, 2])
        else:
            kf_scatter._offsets3d = ([], [], [])

    def redraw(idx):
        idx = int(max(0, min(n - 1, idx)))
        state["idx"] = idx
        row = rows[idx]
        p = xyz[state["arm"]][idx]
        if not np.any(np.isnan(p)):
            cursor._offsets3d = ([p[0]], [p[1]], [p[2]])
        else:
            cursor._offsets3d = ([], [], [])
        header = (f"tick {idx}/{n - 1}   t={row.get('t', 0):.2f}s   "
                  f"wall={row.get('wall_time', '')}\n"
                  f"keyframes marked: {len(keyframes)}  -> {out_path}\n\n")
        body = fmt_pose_block(row, state["arm"])
        kf_list = "\n".join(f"  [{kf['source_idx']:>5}] {kf['name']}"
                            for kf in keyframes[-15:])
        info_text.set_text(header + body + "\n\nrecent keyframes:\n" + kf_list)
        fig.canvas.draw_idle()

    def on_slider(val):
        redraw(slider.val)

    def on_radio(label):
        arm = label.lower()
        state["arm"] = arm
        p = path_for(arm)
        if p is not None:
            line.set_data_3d(p[:, 0], p[:, 1], p[:, 2])
            ax3d.set_xlim(np.nanmin(p[:, 0]), np.nanmax(p[:, 0]))
            ax3d.set_ylim(np.nanmin(p[:, 1]), np.nanmax(p[:, 1]))
            ax3d.set_zlim(np.nanmin(p[:, 2]), np.nanmax(p[:, 2]))
        else:
            line.set_data_3d([], [], [])
        refresh_kf_scatter()
        redraw(state["idx"])

    def mark(_event=None):
        name = name_box.text.strip() or f"kf_{len(keyframes):03d}"
        row = rows[state["idx"]]
        keyframes.append(make_keyframe(row, name, args.traj_file))
        write_keyframes(out_path, keyframes)
        refresh_kf_scatter()
        name_box.set_val(f"kf_{len(keyframes):03d}")
        redraw(state["idx"])

    def undo(_event=None):
        if keyframes:
            keyframes.pop()
            write_keyframes(out_path, keyframes)
            refresh_kf_scatter()
            name_box.set_val(f"kf_{len(keyframes):03d}")
            redraw(state["idx"])

    def on_key(event):
        if event.key == "left":
            slider.set_val(max(0, state["idx"] - 1))
        elif event.key == "right":
            slider.set_val(min(n - 1, state["idx"] + 1))
        elif event.key == "shift+left":
            slider.set_val(max(0, state["idx"] - 10))
        elif event.key == "shift+right":
            slider.set_val(min(n - 1, state["idx"] + 10))
        elif event.key == "u":
            undo()

    slider.on_changed(on_slider)
    radio.on_clicked(on_radio)
    mark_btn.on_clicked(mark)
    undo_btn.on_clicked(undo)
    name_box.on_submit(lambda _text: mark())
    fig.canvas.mpl_connect("key_press_event", on_key)

    refresh_kf_scatter()
    redraw(0)
    plt.show()
    print(f"\n{len(keyframes)} keyframe(s) -> {out_path}")


if __name__ == "__main__":
    main()
