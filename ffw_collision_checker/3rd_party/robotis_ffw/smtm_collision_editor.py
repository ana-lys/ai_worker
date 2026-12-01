#!/usr/bin/env python3
"""Slider editor for the collision shapes, pads and left soft-tip placement of ffw_bg2_smtm.xml (smtm_collision.json).

Two windows: the MuJoCo view (wrist meshes grey, collision shapes coloured, pads white, the selected item
bright yellow) and a control panel:
  * pick a shape or pad; sliders + number boxes for every parameter (mm / deg, link7 frame):
      box      centre x/y/z, half size x/y/z, tilt about link7 y
      capsule  centre x/y/z, length (stretches about the centre), tilt about y, radius, and the end
               points A / B   (+ "keep hook capsules joined": cap1 end B = cap2 end A)
      pad      (flex, collision + visual) box placement as above, plus grid vertices per axis, stiffness
               [kPa], Poisson ratio, damping, mass [g] and the face pinned to the jaw.
               The view shows the pad's outline; the real flex is built on rebuild.
  * jaw angle slider (preview the top jaw items moving with the jaw)
  * live coverage: % of each CAD part's surface inside the collision shapes (assets/ffw_bg2/smtm_parts/*.stl)
  * Save (smtm_collision.json, previous file kept as .bak) / Save + rebuild + check pads (also runs
    generate_smtm.py and the flex stability check smtm_pad_check.py) / Open sim (stepping viewer with the
    real flex pads + wrist camera) / Revert (reload the file) / Reset this item

  ../../scripts/.venv/bin/python smtm_collision_editor.py
"""
import copy
import json
import math
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import tkinter as tk
from pathlib import Path
from tkinter import ttk

import mujoco
import mujoco.viewer
import numpy as np

HERE = Path(__file__).resolve().parent
JSON = HERE / "smtm_collision.json"
PARTS = HERE / "assets" / "ffw_bg2" / "smtm_parts"
HINGE_J = "gripper_r_joint1"
PY = sys.executable

doc = json.loads(JSON.read_text())
shapes = doc["shapes"]
pads = doc.setdefault("pads", {})
tips = doc.setdefault("tips", {})
def tag():
    for p in pads.values():
        p["type"] = "pad"                     # in memory only, removed again on save
    for p in tips.values():
        p["type"] = "tipvis"
tag()
# editable items = entries without "mirror_of" (the same dict objects as in doc); mirror entries follow their source
def build_items():
    it, mir = {}, {}
    for sec in (shapes, pads, tips):
        for n, e in sec.items():
            (mir if "mirror_of" in e else it)[n] = e
    return it, mir
items, mirrors = build_items()
loaded = copy.deepcopy(items)
def mirrored(base, own):
    """same rule as generate_smtm.py: turned 180 deg about the body z axis"""
    out = {**base, **{k: v for k, v in own.items() if k != "mirror_of"}}
    flip = lambda p: [-p[0], -p[1], p[2]]
    for k in ("center", "a", "b"):
        if k in base: out[k] = flip(base[k])
    for k in ("tilt_y", "rot_x"):
        if k in base: out[k] = -base[k]
    if "pin" in base and base["pin"][1] in "xy":
        out["pin"] = ("+" if base["pin"][0] == "-" else "-") + base["pin"][1]
    return out
def resolved(n):
    e = items.get(n) or mirrors[n]
    return mirrored(resolved(e["mirror_of"]), e) if "mirror_of" in e else e

# preview model: the flex pads drawn as plain boxes (geoms named like the pads), so they can move live
PREVIEW_DIR = Path(tempfile.mkdtemp(prefix="smtm_preview_"))
r = subprocess.run([PY, str(HERE / "generate_smtm.py"), "--preview", str(PREVIEW_DIR)], cwd=HERE, capture_output=True, text=True)
if r.returncode != 0:
    sys.exit(f"generate_smtm.py --preview failed:\n{r.stdout}{r.stderr}")
m = mujoco.MjModel.from_xml_path(str(PREVIEW_DIR / "scene_smtm_preview.xml"))
d = mujoco.MjData(m)
geom_name = lambda n: f"{n}_visual" if n in tips else n          # tips are shown by their (rotated) tip mesh
gid = {n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, geom_name(n)) for n in [*items, *mirrors]}
missing = [n for n, g in gid.items() if g < 0]
if missing:
    sys.exit(f"items not in the model: {missing} -- check smtm_collision.json / generate_smtm.py")
jq = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, HINGE_J)]
jq_left = [m.jnt_qposadr[j] for j in (mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"gripper_l_joint{k}") for k in (1, 2, 3, 4)) if j >= 0]
l7 = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "arm_r_link7")
top_b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "gripper_r_top_smtm")
finger_b = {mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n) for n in ("gripper_l_rh_p12_rn_r2", "gripper_l_rh_p12_rn_l2")}

# ---------- look ----------
PAL = [(0.10, 0.50, 1.00), (0.95, 0.45, 0.10), (0.20, 0.80, 0.30), (0.65, 0.30, 0.95),
       (0.95, 0.85, 0.10), (0.10, 0.85, 0.85), (1.00, 0.45, 0.75), (1.00, 0.20, 0.15)]
COLOR = {n: PAL[i % len(PAL)] for i, n in enumerate(shapes)}
COLOR.update({n: (0.97, 0.97, 0.97) for n in pads})
for n, e in mirrors.items():                                      # a mirror takes its source's colour
    COLOR[n] = COLOR.get(e["mirror_of"], (0.6, 0.6, 0.6))
by_geom = {geom_name(n): n for n in [*items, *mirrors]}
base_rgba = m.geom_rgba.copy()
def restyle(selected, show_parts=True):
    sel_mirrors = {n for n, e in mirrors.items() if e["mirror_of"] == selected}
    for g in range(m.ngeom):
        if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_PLANE:
            continue
        b = m.geom_bodyid[g]
        n = by_geom.get(m.geom(g).name)
        collide = bool(m.geom_contype[g] or m.geom_conaffinity[g])
        if n in tips or (n and resolved(n).get("type") == "tipvis"):
            m.geom_rgba[g] = (1.0, 0.85, 0.2, 1.0) if n == selected else (0.95, 0.75, 0.3, 1.0) if n in sel_mirrors else (0.35, 0.35, 0.35, 0.9 if show_parts else 0.15)
        elif n:
            m.geom_group[g] = 0
            base_a = 0.8 if n in pads or (n in mirrors and resolved(n).get("type") == "pad") else 0.35
            if n == selected:
                m.geom_rgba[g] = (1.0, 1.0, 0.2, 0.85)
            elif n in sel_mirrors:
                m.geom_rgba[g] = (1.0, 0.8, 0.3, 0.6)                # the mirror of the selected item
            else:
                m.geom_rgba[g] = (*COLOR.get(n, (0.6, 0.6, 0.6)), base_a)
        elif collide:
            m.geom_rgba[g, 3] = 0.0
        elif b in (l7, top_b) or b in finger_b:
            m.geom_rgba[g] = (0.6, 0.6, 0.6, 0.55 if show_parts else 0.0)
        else:
            m.geom_rgba[g] = (*base_rgba[g][:3], 0.08)

def _qrot_x(deg):
    h = math.radians(deg) / 2
    return np.array([math.cos(h), math.sin(h), 0.0, 0.0])
# MuJoCo re-centres a mesh and folds its internal frame into the geom pose (pos = R_user @ offset,
# quat = q_user * q_mesh). Recover offset and q_mesh of each tip visual from the compiled preview model.
_tip_frame = {}
for _n in [*items, *mirrors]:
    _s = resolved(_n)
    if _s.get("type") == "tipvis":
        _g = gid[_n]; _qu = _qrot_x(_s["rot_x"]); _qi = np.zeros(4); mujoco.mju_negQuat(_qi, _qu)
        _qm = np.zeros(4); mujoco.mju_mulQuat(_qm, _qi, m.geom_quat[_g].copy())
        _off = np.zeros(3); mujoco.mju_rotVecQuat(_off, m.geom_pos[_g].copy(), _qi)
        _tip_frame[_n] = (_off, _qm)

def apply(name):
    """Write one item's placement into the compiled preview model (pos / quat / size / bounds); then its mirrors."""
    s, g = resolved(name), gid[name]
    if s["type"] == "tipvis":
        off, qm = _tip_frame[name]; qu = _qrot_x(s["rot_x"])
        q = np.zeros(4); mujoco.mju_mulQuat(q, qu, qm); m.geom_quat[g] = q
        p = np.zeros(3); mujoco.mju_rotVecQuat(p, off, qu); m.geom_pos[g] = p
    elif s["type"] in ("box", "pad"):
        half = np.array(s["half"]) / 1000
        th = math.radians(s["tilt_y"])
        m.geom_size[g] = half
        m.geom_pos[g] = np.array(s["center"]) / 1000
        m.geom_quat[g] = [math.cos(th / 2), 0, math.sin(th / 2), 0]
        m.geom_rbound[g] = np.linalg.norm(half)
        m.geom_aabb[g] = [0, 0, 0, *half]
    else:
        a, b = np.array(s["a"]) / 1000, np.array(s["b"]) / 1000
        rr, v = s["r"] / 1000, a - b                     # MuJoCo's fromto convention: geom z points B -> A
        hl = max(np.linalg.norm(v) / 2, 1e-6)
        q = np.zeros(4)
        mujoco.mju_quatZ2Vec(q, v if np.linalg.norm(v) > 1e-9 else np.array([0, 0, 1.0]))
        m.geom_size[g] = [rr, hl, 0]
        m.geom_pos[g] = (a + b) / 2
        m.geom_quat[g] = q
        m.geom_rbound[g] = rr + hl
        m.geom_aabb[g] = [0, 0, 0, rr, rr, rr + hl]
    for mn, e in mirrors.items():
        if e["mirror_of"] == name:
            apply(mn)

# ---------- coverage of the CAD parts (collision shapes only) ----------
def stl_samples(p, n=15000, seed=0):
    raw = p.read_bytes(); k = struct.unpack("<I", raw[80:84])[0]
    T = np.frombuffer(raw[84:84 + 50 * k], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("x", "<u2")]))["v"].reshape(-1, 3, 3).astype(float)
    area = 0.5 * np.linalg.norm(np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]), axis=1)
    rng = np.random.default_rng(seed); i = rng.choice(len(T), n, p=area / area.sum())
    r1, r2 = np.sqrt(rng.random(n)), rng.random(n)
    return (1 - r1)[:, None] * T[i, 0] + (r1 * (1 - r2))[:, None] * T[i, 1] + (r1 * r2)[:, None] * T[i, 2]
parts = {p.stem: stl_samples(p) for p in sorted(PARTS.glob("*.stl"))} if PARTS.exists() else {}
def inside(P, s, tol=0.5):
    if s["type"] in ("box", "pad"):
        th = math.radians(s["tilt_y"]); c, sn = math.cos(th), math.sin(th)
        R = np.array([[c, 0, sn], [0, 1, 0], [-sn, 0, c]])
        q = (P - np.array(s["center"])) @ R
        return np.all(np.abs(q) <= np.array(s["half"]) + tol, axis=1)
    a, b = np.array(s["a"]), np.array(s["b"]); ab = b - a
    t = np.clip(((P - a) @ ab) / max(ab @ ab, 1e-9), 0, 1)
    return np.linalg.norm(P - (a + t[:, None] * ab), axis=1) <= s["r"] + tol
def coverage():
    out = {}
    for name, P in parts.items():
        ok = np.zeros(len(P), bool)
        for s in shapes.values():
            if s.get("body") in ("link7", "top"):                 # the CAD parts are in the link7 frame
                ok |= inside(P, s)
        out[name] = 100 * ok.mean()
    return out

# ---------- GUI ----------
root = tk.Tk()
root.title("smtm collision shape + pad editor")
root.geometry("600x1120")
state = {"sel": next(iter(items)), "dirty_cov": True, "parts": True, "last_cov": 0.0}
for n in items:
    apply(n)
restyle(state["sel"])

top = ttk.Frame(root, padding=6); top.pack(fill="x")
ttk.Label(top, text="item").pack(side="left")
sel_var = tk.StringVar(value=state["sel"])
combo = ttk.Combobox(top, textvariable=sel_var, values=list(items), state="readonly", width=22); combo.pack(side="left", padx=6)
info = ttk.Label(top, text="", wraplength=360); info.pack(side="left")

glob = ttk.LabelFrame(root, text="view", padding=6); glob.pack(fill="x", padx=6)
JAW = doc.get("jaw", {"open_deg": -90.0, "closed_deg": 90.0})          # the model's jaw range
jaw_var = tk.DoubleVar(value=0.0)
ttk.Label(glob, text=f"jaw angle [deg] ({JAW['open_deg']:g} flat .. {JAW['closed_deg']:g} touch)").grid(row=0, column=0, sticky="w")
tk.Scale(glob, variable=jaw_var, from_=JAW["open_deg"], to=JAW["closed_deg"], resolution=0.1, orient="horizontal", length=260).grid(row=0, column=1)
left_var = tk.DoubleVar(value=0.0)
ttk.Label(glob, text="left gripper [rad] (0 open .. 1.1 closed)").grid(row=1, column=0, sticky="w")
tk.Scale(glob, variable=left_var, from_=0.0, to=1.1, resolution=0.01, orient="horizontal", length=260).grid(row=1, column=1)
parts_var, join_var = tk.BooleanVar(value=True), tk.BooleanVar(value=True)
ttk.Checkbutton(glob, text="show meshes", variable=parts_var).grid(row=2, column=0, sticky="w")
ttk.Checkbutton(glob, text="keep hook capsules joined (cap1 B = cap2 A)", variable=join_var).grid(row=2, column=1, sticky="w")
ttk.Label(glob, text="left tips: edit the r2 items; the l2 ones follow as mirrors (orange)", foreground="#666").grid(row=3, column=0, columnspan=2, sticky="w")

params = ttk.LabelFrame(root, text="parameters (mm / deg, in the item's body frame)", padding=6); params.pack(fill="both", expand=True, padx=6, pady=4)
cov_box = ttk.LabelFrame(root, text="coverage of the CAD parts (collision shapes, jaw at 0)", padding=6); cov_box.pack(fill="x", padx=6)
cov_lbl = ttk.Label(cov_box, text="", font=("TkFixedFont", 10), justify="left"); cov_lbl.pack(anchor="w")
btns = ttk.Frame(root, padding=6); btns.pack(fill="x")
btns2 = ttk.Frame(root, padding=(6, 0)); btns2.pack(fill="x")
status = tk.Label(root, text="", fg="#226", padx=6, pady=6, wraplength=580, justify="left", anchor="w"); status.pack(fill="x")

# Each control = (label, getter(item) -> value, setter(item, value), slider low, slider high, step)
def _vec(s):
    return np.array(s["b"], float) - np.array(s["a"], float)
def _cap_set_center(i):
    def f(s, v):
        dlt = v - (s["a"][i] + s["b"][i]) / 2; s["a"][i] += dlt; s["b"][i] += dlt
    return f
def _cap_set_length(s, L):
    a, b = np.array(s["a"], float), np.array(s["b"], float); c, v = (a + b) / 2, b - a
    u = v / np.linalg.norm(v) if np.linalg.norm(v) > 1e-9 else np.array([0, 0, 1.0])
    s["a"], s["b"] = (c - u * L / 2).tolist(), (c + u * L / 2).tolist()
def _cap_tilt(s):
    v = _vec(s); return math.degrees(math.atan2(-v[2], v[0]))
def _cap_set_tilt(s, deg):
    a, b = np.array(s["a"], float), np.array(s["b"], float); c, v = (a + b) / 2, b - a
    rxz = math.hypot(v[0], v[2]); th = math.radians(deg)
    v = np.array([rxz * math.cos(th), v[1], -rxz * math.sin(th)])
    s["a"], s["b"] = (c - v / 2).tolist(), (c + v / 2).tolist()
def _item(key, i):
    return (lambda s: s[key][i]), (lambda s, v: s[key].__setitem__(i, v))
def _scalar(key, scale=1.0):
    return (lambda s: s[key] / scale), (lambda s, v: s.__setitem__(key, v * scale))
def _count(i):
    return (lambda s: float(s["count"][i])), (lambda s, v: s["count"].__setitem__(i, int(min(10, max(2, round(v))))))

BOX = [("centre x", *_item("center", 0), -60, 160, 0.1), ("centre y", *_item("center", 1), -80, 80, 0.1),
       ("centre z", *_item("center", 2), -200, 0, 0.1), ("half size x", *_item("half", 0), 0.5, 80, 0.1),
       ("half size y", *_item("half", 1), 0.5, 80, 0.1), ("half size z", *_item("half", 2), 0.5, 80, 0.1),
       ("tilt about y [deg]", *_scalar("tilt_y"), -90, 90, 0.1)]
CONTROLS = {
    "box": BOX,
    "pad": BOX + [("grid vertices x", *_count(0), 2, 10, 1), ("grid vertices y", *_count(1), 2, 10, 1),
                  ("grid vertices z", *_count(2), 2, 10, 1),
                  ("stiffness E [kPa]", *_scalar("young", 1000.0), 1, 200, 1),
                  ("Poisson ratio", *_scalar("poisson"), 0.0, 0.49, 0.01),
                  ("damping", *_scalar("damping"), 0.0, 0.02, 0.0005),
                  ("mass [g]", *_scalar("mass", 0.001), 1, 100, 1)],
    "capsule": [("centre x", lambda s: (s["a"][0] + s["b"][0]) / 2, _cap_set_center(0), -60, 160, 0.1),
                ("centre y", lambda s: (s["a"][1] + s["b"][1]) / 2, _cap_set_center(1), -80, 80, 0.1),
                ("centre z", lambda s: (s["a"][2] + s["b"][2]) / 2, _cap_set_center(2), -200, 0, 0.1),
                ("length (axis)", lambda s: float(np.linalg.norm(_vec(s))), _cap_set_length, 0.0, 160, 0.1),
                ("tilt about y [deg]", _cap_tilt, _cap_set_tilt, -180, 180, 0.1),
                ("radius", *_scalar("r"), 0.5, 60, 0.1),
                ("end A x", *_item("a", 0), -60, 160, 0.1), ("end A y", *_item("a", 1), -80, 80, 0.1), ("end A z", *_item("a", 2), -200, 0, 0.1),
                ("end B x", *_item("b", 0), -60, 160, 0.1), ("end B y", *_item("b", 1), -80, 80, 0.1), ("end B z", *_item("b", 2), -200, 0, 0.1)],
    "tipvis": [("tip mesh rotation about finger x [deg]", *_scalar("rot_x"), -30, 30, 0.01)],
}
SEPARATE_BEFORE = {"end A x", "grid vertices x"}
rows = []                   # (var, getter, step)
PADS_AS_FLEX = bool(doc.get("pads_as_flex", False))
def describe(name):
    s = items[name]
    mir = [n for n, e in mirrors.items() if e["mirror_of"] == name]
    tail = f"  -> mirrored to {', '.join(mir)}" if mir else ""
    if s["type"] == "tipvis":
        return f'{s["body"]}  tip mesh "{s["mesh"]}" rotated {s["rot_x"]:+.2f} deg about the finger x axis{tail}'
    if s["type"] == "box":
        h = s["half"]; return f'{s["body"]}  box {2*h[0]:.1f} x {2*h[1]:.1f} x {2*h[2]:.1f} mm, tilt {s["tilt_y"]:.1f} deg{tail}'
    if s["type"] == "pad":
        h, c = s["half"], s["count"]
        kind = "PAD (flex)" if PADS_AS_FLEX else "PAD (rigid for now; flex settings kept)"
        return (f'{s["body"]}  {kind} {2*h[0]:.1f} x {2*h[1]:.1f} x {2*h[2]:.1f} mm, tilt {s["tilt_y"]:.1f} deg, '
                f'grid {c[0]}x{c[1]}x{c[2]}, E {s["young"]/1000:.0f} kPa, {s["mass"]*1000:.0f} g, pinned {s["pin"]}{tail}')
    L = float(np.linalg.norm(_vec(s)))
    return f'{s["body"]}  capsule r {s["r"]:.1f} mm, axis {L:.1f} mm, total {L + 2*s["r"]:.1f} mm, tilt {_cap_tilt(s):.1f} deg'

def keep_joined():
    if join_var.get() and state["sel"] in ("r_grip_bot_cap1", "r_grip_bot_cap2"):
        c1, c2 = shapes.get("r_grip_bot_cap1"), shapes.get("r_grip_bot_cap2")
        if c1 and c2:
            if state["sel"] == "r_grip_bot_cap1": c2["a"] = list(c1["b"])
            else: c1["b"] = list(c2["a"])

def refresh_controls():
    state["refreshing"] = True
    try:
        for var, get, step in rows:
            v = round(get(items[state["sel"]]), 4)
            try:
                same = abs(float(var.get()) - v) < step / 2
            except (tk.TclError, ValueError):
                same = False
            if not same:
                var.set(v)
    finally:
        state["refreshing"] = False

def build_params(*_):
    for w in params.winfo_children():
        w.destroy()
    rows.clear()
    name = sel_var.get(); state["sel"] = name; s = items[name]
    restyle(name, parts_var.get())
    state["look"] = gid[name]                                   # camera: go to the selected item
    row = 0
    for label, get, setter, lo, hi, step in CONTROLS[s["type"]]:
        if label in SEPARATE_BEFORE:
            ttk.Separator(params).grid(row=row, column=0, columnspan=3, sticky="ew", pady=4); row += 1
            if label == "grid vertices x":
                ttk.Label(params, text="flex (applied on rebuild)", foreground="#666").grid(row=row, column=0, columnspan=3, sticky="w"); row += 1
        val = get(s)
        var = tk.DoubleVar(value=round(val, 4))
        ttk.Label(params, text=label, width=18, wraplength=150).grid(row=row, column=0, sticky="w")
        span = 20 if step >= 0.1 else 0
        tk.Scale(params, variable=var, from_=min(lo, val - span), to=max(hi, val + span), resolution=step, orient="horizontal",
                 length=290, showvalue=False).grid(row=row, column=1)
        ttk.Spinbox(params, textvariable=var, from_=-500, to=500, increment=step, width=8).grid(row=row, column=2, padx=4)
        def on_change(*_, setter=setter, get=get, var=var):
            if state.get("refreshing"):
                return
            try:
                v = float(var.get())
            except (tk.TclError, ValueError):
                return
            sh = items[state["sel"]]
            if abs(get(sh) - v) < 1e-9:
                return
            setter(sh, v)
            keep_joined()
            refresh_controls()
            state["dirty_cov"] = True; state["pending"] = True
            info.config(text=describe(state["sel"]))
        var.trace_add("write", on_change)
        rows.append((var, get, step))
        row += 1
    if s["type"] == "pad":
        ttk.Label(params, text="pinned face (glued to the jaw)", width=26).grid(row=row, column=0, columnspan=2, sticky="w")
        pin_var = tk.StringVar(value=s["pin"])
        pin_box = ttk.Combobox(params, textvariable=pin_var, values=["-z", "+z", "-x", "+x", "-y", "+y"], state="readonly", width=6)
        pin_box.grid(row=row, column=2, padx=4)
        def on_pin(*_):
            items[state["sel"]]["pin"] = pin_var.get(); info.config(text=describe(state["sel"]))
        pin_box.bind("<<ComboboxSelected>>", on_pin)
    info.config(text=describe(name))
combo.bind("<<ComboboxSelected>>", build_params)

def clean_for_json():
    for s in items.values():
        for k in ("center", "half", "a", "b"):
            if k in s: s[k] = [round(x, 3) for x in s[k]]
        for k in ("r", "tilt_y"):
            if k in s: s[k] = round(s[k], 3)
        for k, nd in (("poisson", 3), ("damping", 5), ("mass", 4), ("young", 0), ("rot_x", 3)):
            if k in s: s[k] = round(s[k], nd)
    out = copy.deepcopy(doc)
    out["shapes"] = shapes
    out["pads"] = {n: {k: v for k, v in p.items() if k != "type"} for n, p in pads.items()}
    out["tips"] = {n: {k: v for k, v in p.items() if k != "type"} for n, p in tips.items()}
    return out

def save(rebuild=False):
    bak = JSON.with_suffix(".json.bak")
    shutil.copy2(JSON, bak)
    JSON.write_text(json.dumps(clean_for_json(), indent=1) + "\n")
    msg, color = f"saved {JSON.name} ({time.strftime('%H:%M:%S')}), previous version in {bak.name}", "#226"
    if rebuild:
        r = subprocess.run([PY, str(HERE / "generate_smtm.py")], cwd=HERE, capture_output=True, text=True)
        if r.returncode != 0:
            msg, color = msg + f"\nREBUILD FAILED:\n{r.stdout[-300:]}{r.stderr[-300:]}", "#b00"
        else:
            msg += "\nrebuilt scene_smtm.xml (rigid) + scene_smtm_softpad.xml; checking the soft-pad model (3 s of simulation)..."
            status.config(text=msg, fg=color); root.update()
            c = subprocess.run([PY, str(HERE / "smtm_pad_check.py")], cwd=HERE, capture_output=True, text=True)
            lines = [l for l in c.stdout.splitlines() if l.strip()]
            msg += "\n" + "\n".join(lines[-3:])
            color = "#070" if c.returncode == 0 else "#b00"
    status.config(text=msg, fg=color)

def open_sim():
    subprocess.Popen([PY, str(HERE / "view_with_wristcam.py"), str(HERE / "scene_smtm.xml")], cwd=HERE,
                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    status.config(text="opened the stepping sim (scene_smtm.xml as last rebuilt) + wrist camera window", fg="#226")

def revert():
    fresh = json.loads(JSON.read_text())
    for sec, key in ((shapes, "shapes"), (pads, "pads"), (tips, "tips")):
        sec.clear(); sec.update(fresh.get(key, {}))
    tag()
    it, mir = build_items(); items.clear(); items.update(it); mirrors.clear(); mirrors.update(mir)
    for n in items:
        if n in gid: apply(n)
    build_params(); state["dirty_cov"] = True; status.config(text=f"reloaded {JSON.name}", fg="#226")

def reset_item():
    n = state["sel"]; fresh = copy.deepcopy(loaded[n])
    sec = pads if n in pads else tips if n in tips else shapes
    sec[n] = fresh; items[n] = fresh
    apply(n); build_params(); state["dirty_cov"] = True
    status.config(text=f"{n} reset to the values loaded at start", fg="#226")

ttk.Button(btns, text="Save", command=save).pack(side="left", padx=3)
ttk.Button(btns, text="Save + rebuild + check", command=lambda: save(True)).pack(side="left", padx=3)
ttk.Button(btns, text="Open sim", command=open_sim).pack(side="left", padx=3)
ttk.Button(btns2, text="Revert (reload file)", command=revert).pack(side="left", padx=3)
ttk.Button(btns2, text="Reset this item", command=reset_item).pack(side="left", padx=3)
build_params()

viewer = mujoco.viewer.launch_passive(m, d)
with viewer.lock():
    viewer.opt.sitegroup[:] = 0
    mujoco.mj_forward(m, d)
    viewer.cam.lookat[:] = d.xpos[l7] + d.xmat[l7].reshape(3, 3) @ np.array([0.03, 0, -0.14])
    viewer.cam.distance = 0.35

def tick():
    if not viewer.is_running():
        root.destroy(); return
    with viewer.lock():
        if state.pop("pending", False):
            for n in items: apply(n)
        if parts_var.get() != state["parts"]:
            state["parts"] = parts_var.get(); restyle(state["sel"], state["parts"])
        d.qpos[jq] = math.radians(jaw_var.get())
        for q in jq_left:                                     # left gripper: the 4 finger joints move together
            d.qpos[q] = left_var.get()
        mujoco.mj_forward(m, d)
        g = state.pop("look", None)
        if g is not None and g >= 0:                          # camera onto the newly selected item
            viewer.cam.lookat[:] = d.geom_xpos[g]
            viewer.cam.distance = 0.3
    viewer.sync()
    if state["dirty_cov"] and time.time() - state["last_cov"] > 0.3 and parts:
        cov = coverage(); state["dirty_cov"] = False; state["last_cov"] = time.time()
        cov_lbl.config(text="\n".join(f"{k:14s} {v:5.1f} %" for k, v in cov.items()))
    root.after(33, tick)
root.after(100, tick)
root.protocol("WM_DELETE_WINDOW", root.destroy)     # closing the passive viewer from code can crash mujoco 3.x,
root.mainloop()                                    # so just leave the process when either window closes
shutil.rmtree(PREVIEW_DIR, ignore_errors=True)
os._exit(0)
