#!/usr/bin/env python3
"""MuJoCo viewer (sliders, physics) plus a live window for a model camera (default wrist_cam_r).

The viewer runs the model as the file defines it (physics stepped in real time, Control sliders act on
the actuators). Every frame the chosen camera is rendered from the same simulation state and shown in a
second window. Closing either window ends both.

  ../../scripts/.venv/bin/python view_with_wristcam.py                       # scene_smtm.xml, wrist_cam_r
  ../../scripts/.venv/bin/python view_with_wristcam.py scene_smtm.xml --camera wrist_cam_r --size 640x480
"""
import argparse
import os
import time
import tkinter as tk
from pathlib import Path

import mujoco
import mujoco.viewer
from PIL import Image, ImageTk

HERE = Path(__file__).resolve().parent
ap = argparse.ArgumentParser()
ap.add_argument("scene", nargs="?", default=str(HERE / "scene_smtm.xml"))
ap.add_argument("--camera", default="wrist_cam_r")
ap.add_argument("--size", default="640x480", help="camera image WxH")
ap.add_argument("--fps", type=float, default=30.0, help="camera window refresh rate")
a = ap.parse_args()
W, H = (int(x) for x in a.size.split("x"))

m = mujoco.MjModel.from_xml_path(a.scene)
d = mujoco.MjData(m)
if mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, a.camera) < 0:
    raise SystemExit(f"no camera {a.camera!r} in {a.scene}; cameras: {[m.camera(i).name for i in range(m.ncam)]}")
m.vis.global_.offwidth, m.vis.global_.offheight = max(W, m.vis.global_.offwidth), max(H, m.vis.global_.offheight)
if m.nkey:
    mujoco.mj_resetDataKeyframe(m, d, 0)
mujoco.mj_forward(m, d)

root = tk.Tk()
root.title(f"{a.camera} ({Path(a.scene).name})")
label = tk.Label(root, bg="black"); label.pack()
info = tk.Label(root, text="", anchor="w", font=("TkFixedFont", 9)); info.pack(fill="x")

viewer = mujoco.viewer.launch_passive(m, d)
renderer = mujoco.Renderer(m, H, W)
opt = mujoco.MjvOption(); opt.sitegroup[:] = 0          # no site markers in the camera image
t_wall0, t_sim0 = time.perf_counter(), d.time
state = {"last": 0.0}

def tick():
    if not viewer.is_running():
        root.destroy(); return
    # physics in real time (catch up to the wall clock, at most 50 steps per frame)
    with viewer.lock():
        target = t_sim0 + (time.perf_counter() - t_wall0)
        n = 0
        while d.time < target and n < 50:
            mujoco.mj_step(m, d); n += 1
        renderer.update_scene(d, camera=a.camera, scene_option=opt)
        sim_t = d.time
    viewer.sync()
    now = time.perf_counter()
    if now - state["last"] >= 1.0 / a.fps:
        state["last"] = now
        img = ImageTk.PhotoImage(Image.fromarray(renderer.render()))
        label.configure(image=img); label.image = img
        info.configure(text=f" sim t = {sim_t:7.2f} s   camera {a.camera}  {W}x{H}")
    root.after(5, tick)

root.after(50, tick)
root.protocol("WM_DELETE_WINDOW", root.destroy)
root.mainloop()
os._exit(0)                                              # closing the passive viewer from code can crash mujoco 3.x
