#!/usr/bin/env python3
"""Right-wrist inertials for the smtm model -> assets/ffw_bg2/arm_r_link7_smtm_inertia.json (read by generate_smtm.py).

Rough estimate from the CAD part meshes (assets/ffw_bg2/smtm_parts/, link7 frame) with uniform density per part:
  arm_r_link7           link7 alone = ffw_description URDF (follower/ffw_follower_body.xacro arm_r_link7, ROBOTIS CAD):
                        166.9 g. Same frame as the MJCF body (joint origin 0 0 -0.0885, axis x, same mesh). ffw_bg2.xml's
                        384.4 g also contained the RH-P12 base (236 g) the smtm wrist removed. Cross-check printed:
                        384.4 g minus the base spread over base.stl gives ~148 g (its inertia is not physical).
  gripper_r_mount_smtm  (welded) XH540-V270-R 165 g (datasheet) over motor.stl
                        + printed PETG at 90 % fill: extender, bottom jaw
                        + aluminium camera bracket (solid 2.70 g/cm3) = the bracket shell of camera_holder.stl
  gripper_r_top_smtm    printed PETG 90 % fill (top_jaw.stl) + the XM540 front and rear horns (aluminium, exact CAD
                        mass props in smtm_parts/horns_massprops.json; taken out of the 165 g motor); body frame =
                        link7 frame at jaw angle 0
  camera_r_link         D405 60 g (datasheet) over the camera block shell of camera_holder.stl, in the camera body frame
Not included: screws, cables. Re-run after changing a part or a density:

  ../../scripts/.venv/bin/python smtm_wrist_inertia.py && ../../scripts/.venv/bin/python generate_smtm.py
"""
import json
import struct
from collections import defaultdict
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
PARTS = HERE / "assets/ffw_bg2/smtm_parts"
OUT = HERE / "assets/ffw_bg2/arm_r_link7_smtm_inertia.json"
PETG, FILL, ALU = 1270.0, 0.90, 2700.0          # kg/m3, print fill fraction
M_MOTOR, M_D405, M_RHP12_BASE = 0.165, 0.060, 0.236


def stl(p):
    b = Path(p).read_bytes()
    n = struct.unpack("<I", b[80:84])[0]
    return np.frombuffer(b[84:84 + n * 50], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))["v"] \
        .reshape(-1, 3, 3).astype(float) / 1000.0


def massprops(tri, rho=None, mass=None):
    """closed mesh -> (mass, com, inertia about com), uniform density (signed tetrahedra)"""
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    vol6 = np.einsum("ij,ij->i", a, np.cross(b, c))
    if vol6.sum() < 0:
        b, c, vol6 = c, b, -vol6
    V = vol6.sum() / 6
    com = ((a + b + c) * vol6[:, None]).sum(0) / (4 * vol6.sum())
    def cov(i, j):
        return (vol6 / 120 * (2 * (a[:, i] * a[:, j] + b[:, i] * b[:, j] + c[:, i] * c[:, j]) + a[:, i] * b[:, j]
                              + a[:, j] * b[:, i] + a[:, i] * c[:, j] + a[:, j] * c[:, i] + b[:, i] * c[:, j] + b[:, j] * c[:, i])).sum()
    C = np.array([[cov(i, j) for j in range(3)] for i in range(3)])
    m = mass if mass is not None else rho * V
    C *= m / V
    I0 = np.trace(C) * np.eye(3) - C
    return m, com, I0 - m * (com @ com * np.eye(3) - np.outer(com, com))


def shift(m, c, I, p):
    d = c - p
    return I + m * (d @ d * np.eye(3) - np.outer(d, d))


def combine(parts):
    M = sum(p[0] for p in parts)
    c = sum(p[0] * p[1] for p in parts) / M
    return M, c, sum(shift(*p, c) for p in parts)


def shells(t):
    """split a mesh into its connected solids, largest first"""
    _, inv = np.unique(np.round(t.reshape(-1, 3) * 1e6).astype(np.int64), axis=0, return_inverse=True)
    idx = inv.reshape(-1, 3)
    par = np.arange(idx.max() + 1)
    def f(x):
        while par[x] != x:
            par[x] = par[par[x]]
            x = par[x]
        return x
    for a, b, c in idx:
        for x, y in ((a, b), (b, c)):
            rx, ry = f(x), f(y)
            if rx != ry:
                par[rx] = ry
    g = defaultdict(list)
    for k, row in enumerate(idx):
        g[f(row[0])].append(k)
    return sorted((t[ks] for ks in g.values()), key=len, reverse=True)


def entry(m, c, I, note):
    return {"mass": round(float(m), 6), "pos": [round(float(x), 7) for x in c],
            "fullinertia": [float(f"{x:.6e}") for x in (I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2])], "note": note}


# cross-check only (needs the full ffw_bg2 model + its meshes; skipped when they are not there, e.g. in the zip):
# ffw_bg2 link7 minus the RH-P12 base (base.stl as mounted in ffw_bg2.xml: pos 0 0 -0.078, quat 0 0 1 0)
try:
    mo = mujoco.MjModel.from_xml_path(str(HERE / "scene.xml"))
    do = mujoco.MjData(mo)
    mujoco.mj_forward(mo, do)
    b7 = mo.body("arm_r_link7").id
    R7 = do.xmat[b7].reshape(3, 3)
    l7 = (mo.body_mass[b7], R7.T @ (do.xipos[b7] - do.xpos[b7]))
    Rq = np.zeros(9)
    mujoco.mju_quat2Mat(Rq, np.array([0, 0, 1, 0.0]))
    base = massprops(stl(HERE / "assets/rh_p12_rn/base.stl") @ Rq.reshape(3, 3).T + np.array([0, 0, -0.078]), mass=M_RHP12_BASE)
    m = l7[0] - base[0]
    c = (l7[0] * l7[1] - base[0] * base[1]) / m
    print(f"cross-check: ffw_bg2 link7 minus RH-P12 base = {m * 1000:.1f} g, com {np.round(c * 1000, 1)} mm")
except Exception as e:
    print(f"cross-check skipped ({str(e).splitlines()[0][:80]})")
# link7 alone from the URDF (ixx iyy izz ixy ixz iyz)
_I = [1.046318100e-04, 4.514078500e-04, 4.156884400e-04, -1.906515900e-05, 1.097223300e-05, 6.013716400e-07]
link7 = (1.668563000e-01, np.array([2.546836200e-02, 1.396001200e-03, -5.539533100e-02]),
         np.array([[_I[0], _I[3], _I[4]], [_I[3], _I[1], _I[5]], [_I[4], _I[5], _I[2]]]))

P = {n: stl(PARTS / f"{n}.stl") for n in ("motor", "bottom_jaw", "top_jaw", "extender", "camera_holder")}
cam_block, bracket = shells(P["camera_holder"])[:2]
_h = json.loads((PARTS / "horns_massprops.json").read_text())       # horns turn with the jaw (2026-11-27)
horns = (ALU * _h["volume_m3"], np.array(_h["com_m"]), ALU * np.array(_h["inertia_per_density"]))
motor = massprops(P["motor"], mass=M_MOTOR - horns[0])   # motor.stl still holds the horn volume: com error < 0.5 mm
extender = massprops(P["extender"], rho=PETG * FILL)
bottom = massprops(P["bottom_jaw"], rho=PETG * FILL)
alu = massprops(bracket, rho=ALU)
top_jaw = massprops(P["top_jaw"], rho=PETG * FILL)
top = combine([top_jaw, horns])
cam = massprops(cam_block, mass=M_D405)
mount = combine([motor, extender, bottom, alu])

# camera inertial in the camera_r_link body frame (pose from arm_r_link7_smtm.json)
cj = json.loads((HERE / "assets/ffw_bg2/arm_r_link7_smtm.json").read_text())["camera_r_link"]
Rc = np.zeros(9)
mujoco.mju_quat2Mat(Rc, np.array(cj["quat_wxyz"], float))
Rc = Rc.reshape(3, 3)
cam_c = Rc.T @ (cam[1] - np.array(cj["pos_m"]))
cam_I = Rc.T @ cam[2] @ Rc

out = {
    "_about": "generated by smtm_wrist_inertia.py -- right-wrist inertials (MJCF units: m, kg, kg*m2; fullinertia = "
              "ixx iyy izz ixy ixz iyz about pos). Rough CAD-based estimate, see the script docstring.",
    "assumptions": {"PETG_kg_m3": PETG, "print_fill": FILL, "aluminium_kg_m3": ALU, "XH540_V270_R_kg": M_MOTOR,
                    "D405_kg": M_D405, "RH_P12_base_removed_kg": M_RHP12_BASE},
    "parts_g": {k: round(v[0] * 1000, 1) for k, v in (("link7_alone", link7), ("XH540_V270_R", motor), ("extender_PETG", extender),
                ("bottom_jaw_PETG", bottom), ("camera_bracket_alu", alu), ("top_jaw_PETG", top_jaw), ("XM540_horns_alu", horns), ("D405", cam))},
    "arm_r_link7": entry(*link7, "link7 alone, URDF value (frame arm_r_link7)"),
    "gripper_r_mount_smtm": entry(*mount, "motor + extender + bottom jaw + aluminium camera bracket (frame arm_r_link7)"),
    "gripper_r_top_smtm": entry(*top, "top jaw + XM540 front/rear horns (frame = arm_r_link7 at jaw angle 0)"),
    "camera_r_link": entry(cam[0], cam_c, cam_I, "D405 (frame camera_r_link)"),
}
OUT.write_text(json.dumps(out, indent=1) + "\n")
tot = combine([link7, mount, top, cam])
print("parts [g]:", out["parts_g"])
print(f"right wrist total {tot[0] * 1000:.1f} g, com {np.round(tot[1] * 1000, 1)} mm (link7 frame) -> {OUT.name}")
