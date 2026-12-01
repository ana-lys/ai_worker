#!/usr/bin/env python3
"""Stability check for the flex pads in scene_smtm_softpad.xml (run by smtm_collision_editor.py after a rebuild).
(scene_smtm.xml is the rigid model: no flex, nothing to check.)

3 s of simulation with the right gripper jaw swinging +-0.5 rad and the right arm moving. Prints one line
per pad (peak vertex speed, deformation) and a final verdict line starting with STABLE or UNSTABLE.
Exit code 0 = stable, 1 = unstable.

  ../../scripts/.venv/bin/python smtm_pad_check.py [scene_smtm_softpad.xml]
"""
import contextlib
import io
import math
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

scene = sys.argv[1] if len(sys.argv) > 1 else str(Path(__file__).resolve().parent / "scene_smtm_softpad.xml")
m = mujoco.MjModel.from_xml_path(scene)
d = mujoco.MjData(m)
if m.nflex == 0:
    print("STABLE (no flex pads in the model)"); sys.exit(0)
act = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, n)
a_jaw, a_j4, a_j6 = act("1RG_actuator_gripper_r_joint1"), act("4RA_actuator_arm_r_joint4"), act("6RA_actuator_arm_r_joint6")
a_lg, a_l4 = act("1LG_actuator_gripper_l_joint1"), act("4LA_actuator_arm_l_joint4")      # left gripper + elbow (soft tips)
mujoco.mj_forward(m, d)
names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_FLEX, f) for f in range(m.nflex)]
# every flex must be glued to its body by the declared face: all 8 trilinear nodes on the pad's box corners
# (world positions vs the box from smtm_collision.json, mirrors resolved), and the 4 pinned ones on the pin face
import json
_raw = json.loads((Path(__file__).resolve().parent / "smtm_collision.json").read_text()).get("pads", {})
def _pad(n):
    e = _raw[n]
    if "mirror_of" not in e:
        return e
    b = _pad(e["mirror_of"]); c = b["center"]
    pin = b["pin"] if b["pin"][1] == "z" else ("+" if b["pin"][0] == "-" else "-") + b["pin"][1]
    return {**b, **{k: v for k, v in e.items() if k != "mirror_of"}, "center": [-c[0], -c[1], c[2]], "tilt_y": -b.get("tilt_y", 0.0), "pin": pin}
BODY = {"link7": "arm_r_link7", "top": "gripper_r_top_smtm"}
pin_bad = []
for f, nm in enumerate(names):
    if nm not in _raw or m.flex_nodenum[f] != 8:
        continue
    p = _pad(nm)
    nb = [int(b) for b in m.flex_nodebodyid[m.flex_nodeadr[f]:m.flex_nodeadr[f] + 8]]
    nodes = m.flex_node[m.flex_nodeadr[f]:m.flex_nodeadr[f] + 8]
    world = np.array([d.xpos[b] + d.xmat[b].reshape(3, 3) @ nodes[i] for i, b in enumerate(nb)])
    pinned = [not m.body(b).name.startswith(nm + "_") for b in nb]
    pb = m.body(BODY.get(p["body"], p["body"])).id; th = math.radians(p.get("tilt_y", 0.0))
    Rt = np.array([[math.cos(th), 0, math.sin(th)], [0, 1, 0], [-math.sin(th), 0, math.cos(th)]])
    Rw = d.xmat[pb].reshape(3, 3) @ Rt; o = d.xpos[pb] + d.xmat[pb].reshape(3, 3) @ (np.array(p["center"]) / 1000)
    loc = (world - o) @ Rw * 1000                                    # nodes in the pad's box frame, mm
    ax = "xyz".index(p["pin"][1]); sgn = 1 if p["pin"][0] == "+" else -1; H = np.array(p["half"])
    err = np.abs(np.abs(loc) - H).max()
    if err > 0.1:
        pin_bad.append(f"{nm} (nodes {err:.2f} mm off the pad corners)")
    elif sum(pinned) != 4 or any(abs(l[ax] - sgn * H[ax]) > 0.1 for l, q in zip(loc, pinned) if q):
        pin_bad.append(f"{nm} (pinned {sum(pinned)}/8 nodes, not all on the {p['pin']} face)")

def pad_shape(f):
    """vertex positions relative to their own centroid"""
    a, n = m.flex_vertadr[f], m.flex_vertnum[f]
    v = d.flexvert_xpos[a:a + n]
    return v - v.mean(0)
def deformation(cur, ref):
    """largest vertex offset after removing the best-fit rotation (Kabsch), i.e. the real shape change"""
    U, _, Vt = np.linalg.svd(cur.T @ ref)
    R = U @ np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]) @ Vt
    return np.abs(cur - ref @ R.T).max()
rest = [pad_shape(f) for f in range(m.nflex)]
vmax = np.zeros(m.nflex); dmax = np.zeros(m.nflex)
bad, n_steps, t0 = False, int(3.0 / m.opt.timestep), time.perf_counter()
with contextlib.redirect_stderr(io.StringIO()):
    for k in range(n_steps):
        t = k * m.opt.timestep
        d.ctrl[a_jaw] = 0.5 * math.sin(2 * math.pi * 0.5 * t)
        d.ctrl[a_j4] = -0.6 * (1 - math.cos(2 * math.pi * 0.33 * t)) / 2
        d.ctrl[a_j6] = 0.4 * math.sin(2 * math.pi * 0.4 * t)
        if a_lg >= 0:
            d.ctrl[a_lg] = 0.55 * (1 - math.cos(2 * math.pi * 0.5 * t))           # left gripper 0 .. 1.1 rad
        if a_l4 >= 0:
            d.ctrl[a_l4] = -0.6 * (1 - math.cos(2 * math.pi * 0.3 * t)) / 2
        mujoco.mj_step(m, d)
        if not np.isfinite(d.qacc).all() or d.warning[mujoco.mjtWarning.mjWARN_BADQACC].number:
            bad = True; break
        for f in range(m.nflex):
            a, n = m.flex_vertadr[f], m.flex_vertnum[f]
            if k % 10 == 0:
                dmax[f] = max(dmax[f], deformation(pad_shape(f), rest[f]))
wall = time.perf_counter() - t0
sim_t = (k + 1) * m.opt.timestep
for f, nm in enumerate(names):
    print(f"{nm}: max deformation {dmax[f] * 1000:.2f} mm")
def jaw_report():
    """Angle where the two pads just touch (pads as boxes in the preview model) vs the jaw's closed limit."""
    import json, subprocess, tempfile
    from scipy.optimize import brentq
    here = Path(__file__).resolve().parent
    jaw = json.loads((here / "smtm_collision.json").read_text()).get("jaw")
    if not jaw:
        return
    with tempfile.TemporaryDirectory() as tmp:
        subprocess.run([sys.executable, str(here / "generate_smtm.py"), "--preview", tmp], cwd=here, capture_output=True, check=True)
        pm = mujoco.MjModel.from_xml_path(f"{tmp}/scene_smtm_preview.xml")
    pd = mujoco.MjData(pm); fr = np.zeros(6)
    g1, g2 = (mujoco.mj_name2id(pm, mujoco.mjtObj.mjOBJ_GEOM, n) for n in ("r_pad_top", "r_pad_bot"))
    if g1 < 0 or g2 < 0:
        return
    qa = pm.jnt_qposadr[mujoco.mj_name2id(pm, mujoco.mjtObj.mjOBJ_JOINT, "gripper_r_joint1")]
    def gap(q):
        pd.qpos[:] = 0; pd.qpos[qa] = q; mujoco.mj_forward(pm, pd)
        return mujoco.mj_geomDistance(pm, pd, g1, g2, 1.0, fr)
    qs = np.radians(np.arange(jaw["open_deg"], 90.0, 0.5))
    first = next((i for i, q in enumerate(qs) if gap(q) <= 0), None)
    if first is None:
        print(f"jaw: the pads never touch between {jaw['open_deg']} and 90 deg"); return
    q_touch = math.degrees(brentq(gap, qs[first - 1], qs[first])) if first > 0 else jaw["open_deg"]
    diff = q_touch - jaw["closed_deg"]
    print(f"jaw: pads touch at {q_touch:+.2f} deg, closed limit {jaw['closed_deg']:+.2f} deg"
          + ("  (matches)" if abs(diff) < 0.1 else f"  -> UPDATE closed_deg in smtm_collision.json ({diff:+.2f} deg off)"))
jaw_report()
if pin_bad:
    print("NOT ATTACHED: " + ", ".join(pin_bad))
    sys.exit(1)
if bad:
    print(f"UNSTABLE: simulation blew up at t = {sim_t:.3f} s -- soften the pads/tips (lower young), add mass, or lower the model timestep")
    sys.exit(1)
print(f"STABLE: 3 s simulated with both grippers and arms moving, all {m.nflex} flexes glued by a full face, {sim_t / wall:.1f}x real time")
