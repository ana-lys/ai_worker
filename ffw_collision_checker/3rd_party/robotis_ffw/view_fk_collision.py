#!/usr/bin/env python3
"""FK viewer with live collision display.

The Control sliders are joint angles (no physics, like view_fk.py). Every frame runs mj_forward, i.e.
the model's own collision detection, and draws:
  red sphere + line      real overlap (distance <= 0)
  orange sphere + line   near miss (0 < distance < --near, default 30 mm)
Contacts farther than --near are reported by MuJoCo (margin/gap) but not drawn.
The overlay text lists the drawn pairs with their contype groups. Links and their collision shapes are
coloured per link number (same on both arms).

  ../../scripts/.venv/bin/python view_fk_collision.py                    # scene_smtm.xml
  ../../scripts/.venv/bin/python view_fk_collision.py scene.xml --near 0.05 --no-shapes
"""
import argparse
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("scene", nargs="?", default=str(Path(__file__).with_name("scene_smtm.xml")))
ap.add_argument("--near", type=float, default=0.03, help="draw contacts closer than this [m]")
ap.add_argument("--no-shapes", action="store_true", help="don't show the arm collision shapes")
ap.add_argument("--pose", default="", help="start pose, e.g. arm_r_joint4=-2.61,arm_r_joint6=-1.5")
ap.add_argument("--look", default="", help="aim the camera at this body, e.g. arm_r_link6")
a = ap.parse_args()

m = mujoco.MjModel.from_xml_path(a.scene)
d = mujoco.MjData(m)

PAL = {1: (0.95, 0.45, 0.10), 2: (0.95, 0.85, 0.10), 3: (0.90, 0.15, 0.15), 4: (0.15, 0.80, 0.20),
       5: (0.20, 0.40, 1.00), 6: (0.65, 0.25, 0.90), 7: (0.10, 0.85, 0.85), "gripper": (1.0, 0.45, 0.75)}
def link_key(bn):
    if bn.startswith(("arm_l_link", "arm_r_link")) and bn[-1].isdigit():
        return int(bn[-1])
    if bn.startswith("gripper_"):
        return "gripper"
for g in range(m.ngeom):
    if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_PLANE:
        continue
    k = link_key(m.body(m.geom_bodyid[g]).name)
    collide = bool(m.geom_contype[g] or m.geom_conaffinity[g])
    if k is None:
        m.geom_rgba[g] = (0.6, 0.6, 0.6, 0.0 if collide else 1.0)
    elif collide:
        m.geom_rgba[g] = (*PAL[k], 0.0 if a.no_shapes else 0.35)
        m.geom_group[g] = 0
    else:
        m.geom_rgba[g] = (*PAL[k], 1.0)

act_q = [(i, m.jnt_qposadr[m.actuator_trnid[i, 0]]) for i in range(m.nu) if m.actuator_trntype[i] == mujoco.mjtTrn.mjTRN_JOINT]
mimic = [(m.jnt_qposadr[m.eq_obj1id[e]], m.jnt_qposadr[m.eq_obj2id[e]], m.eq_data[e, :5].copy())
         for e in range(m.neq) if m.eq_type[e] == mujoco.mjtEq.mjEQ_JOINT and m.eq_obj2id[e] >= 0]
for item in filter(None, a.pose.split(",")):
    name, val = item.split("=")
    d.qpos[m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name.strip())]] = float(val)
for i, qa in act_q:
    d.ctrl[i] = d.qpos[qa]

RED, ORANGE = np.array([1, 0.05, 0.05, 1], np.float32), np.array([1, 0.6, 0.0, 1], np.float32)
def collisions():
    """(name1, name2, contype1, contype2, dist, p1, p2) for contacts closer than --near, closest per pair."""
    best = {}
    for i in range(d.ncon):
        c = d.contact[i]
        if c.dist >= a.near:
            continue
        g1, g2 = c.geom1, c.geom2
        n1, n2 = m.body(m.geom_bodyid[g1]).name or "world", m.body(m.geom_bodyid[g2]).name or "world"
        key = tuple(sorted((n1, n2)))
        if key not in best or c.dist < best[key][4]:
            nrm = c.frame[:3]
            best[key] = (n1, n2, int(m.geom_contype[g1]), int(m.geom_contype[g2]), c.dist,
                         c.pos - nrm * c.dist / 2, c.pos + nrm * c.dist / 2)
    return sorted(best.values(), key=lambda r: r[4])

def draw(scn, hits):
    scn.ngeom = 0
    for n1, n2, t1, t2, dist, p1, p2 in hits:
        col = RED if dist <= 0 else ORANGE
        if scn.ngeom + 2 > scn.maxgeom:
            break
        mujoco.mjv_initGeom(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE, np.array([0.012, 0, 0]),
                            (p1 + p2) / 2, np.eye(3).flatten(), col)
        scn.ngeom += 1
        g = scn.geoms[scn.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.zeros(9), col)
        if np.linalg.norm(p2 - p1) > 1e-4:
            mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.003, p1, p2)
            scn.ngeom += 1

def text(hits):
    if not hits:
        return "no collisions", f"(nothing closer than {a.near * 1000:.0f} mm)"
    left = "\n".join(f"{n1} <-> {n2}" for n1, n2, *_ in hits[:20])
    right = "\n".join(f"{'HIT ' if dist <= 0 else 'near'} {dist * 1000:+6.1f} mm  grp {t1}<->{t2}" for _, _, t1, t2, dist, _, _ in hits[:20])
    return left, right

print(f"{Path(a.scene).name}: {len(act_q)} sliders -> joints (FK, no physics); drawing contacts closer than {a.near * 1000:.0f} mm")
with mujoco.viewer.launch_passive(m, d) as v:
    with v.lock():
        v.opt.sitegroup[:] = 0
        if a.look:
            mujoco.mj_forward(m, d)
            v.cam.lookat[:] = d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, a.look)]
            v.cam.distance = 0.6
    last = None
    while v.is_running():
        with v.lock():
            for i, qa in act_q:
                d.qpos[qa] = d.ctrl[i]
            for q1, q2, c in mimic:
                x = d.qpos[q2]
                d.qpos[q1] = c[0] + c[1] * x + c[2] * x ** 2 + c[3] * x ** 3 + c[4] * x ** 4
            d.qvel[:] = 0
            mujoco.mj_forward(m, d)
            hits = collisions()
            draw(v.user_scn, hits)
        if hasattr(v, "set_texts"):
            l, r = text(hits)
            v.set_texts((mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPRIGHT, l, r))
        sig = tuple((h[0], h[1], round(h[4], 3)) for h in hits)
        if sig != last:
            last = sig
            print("collisions:", "none" if not hits else "; ".join(f"{h[0]}<->{h[1]} {h[4] * 1000:+.1f} mm (grp {h[2]}<->{h[3]})" for h in hits), flush=True)
        v.sync()
        time.sleep(1 / 30)
