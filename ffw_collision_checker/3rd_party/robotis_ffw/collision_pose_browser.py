#!/usr/bin/env python3
"""Browse collision-pair poses (FK only, no physics).

Two lists, both over every geom pair the contype/conaffinity masks let collide (MuJoCo parent filter
applied), sampled over only the joints that move that pair (others at 0):

  touch  pairs that really overlap (margin 0) in some pose: up to --per-pair poses, deepest first.
         Pairs already <exclude>d are skipped.
  near   pairs that NEVER touch (margin 0, in any pose -- random samples + a local search) but come
         closer than --near-max (default 0.2 m, what margin 0.1 per geom flags): their closest poses.
         Includes pairs that are already <exclude>d (marked) -- these are the ghost-force candidates.

  ../../scripts/.venv/bin/python collision_pose_browser.py --scan touch     -> collision_touch_<model>.json
  ../../scripts/.venv/bin/python collision_pose_browser.py --scan near      -> collision_near_<model>.json
  ../../scripts/.venv/bin/python collision_pose_browser.py [touch|near]     browse (default near)

Keys: LEFT / RIGHT = previous / next pose of this pair, UP / DOWN = previous / next pair.
A big arrow points at the closest points (from mj_geomDistance); only the pair's collision shapes are
drawn (body 1 red, body 2 blue), everything else is faded.
"""
import argparse
import itertools
import json
import time
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
ap = argparse.ArgumentParser()
ap.add_argument("mode", nargs="?", default="near", choices=["touch", "near"])
ap.add_argument("--scene", default=str(HERE / "scene_smtm.xml"))
ap.add_argument("--scan", action="store_true", help="compute the list for MODE instead of browsing")
ap.add_argument("--samples", type=int, default=4000, help="random samples per pair")
ap.add_argument("--per-pair", type=int, default=6)
ap.add_argument("--min-depth", type=float, default=0.001, help="touch list: overlap deeper than this [m]")
ap.add_argument("--near-max", type=float, default=0.2, help="near list: closest distance below this [m]")
a = ap.parse_args()
DATA = HERE / f"collision_{a.mode}_{Path(a.scene).stem.replace('scene_', '')}.json"

m = mujoco.MjModel.from_xml_path(a.scene)
d = mujoco.MjData(m)
bname = lambda b: m.body(b).name or "world"
FR = np.zeros(6)


def excluded_set():
    s = set()
    for sig in m.exclude_signature:
        b1, b2 = int(sig) >> 16, int(sig) & 0xFFFF
        s |= {(b1, b2), (b2, b1)}
    return s


def mask_pairs():
    """{(b1, b2): [(g1, g2), ...]} for every geom pair the masks + parent filter allow (excludes ignored)."""
    cg = [g for g in range(m.ngeom) if m.geom_contype[g] or m.geom_conaffinity[g]]
    pairs = {}
    for g1, g2 in itertools.combinations(cg, 2):
        b1, b2 = int(m.geom_bodyid[g1]), int(m.geom_bodyid[g2])
        if b1 == b2:
            continue
        if not (m.geom_contype[g1] & m.geom_conaffinity[g2] or m.geom_contype[g2] & m.geom_conaffinity[g1]):
            continue
        w1, w2 = m.body_weldid[b1], m.body_weldid[b2]
        if w1 == w2 or (w1 == 0 and w2 == 0):
            continue
        if m.body_parentid[w1] == w2 or m.body_parentid[w2] == w1:
            continue
        pairs.setdefault(tuple(sorted((b1, b2))), []).append((g1, g2))
    return pairs


def chain_joints(b):
    js = set()
    while b > 0:
        js |= {j for j in range(m.njnt) if m.jnt_bodyid[j] == b}
        b = m.body_parentid[b]
    return js


def pair_distance(gp):
    """Closest distance of a pair at the current kinematics, with the closest points."""
    best, pts = 9.0, None
    for g1, g2 in gp:
        dist = mujoco.mj_geomDistance(m, d, g1, g2, 2.0, FR)
        if dist < best:
            best, pts = dist, FR.copy()
    return best, pts


def scan():
    from scipy.optimize import minimize
    excl = excluded_set()
    rng = np.random.default_rng(0)
    out, t0, n_hidden = [], time.time(), 0
    for (b1, b2), gp in sorted(mask_pairs().items(), key=lambda kv: (bname(kv[0][0]), bname(kv[0][1]))):
        is_excl = (b1, b2) in excl
        if a.mode == "touch" and is_excl:
            continue
        J = sorted(chain_joints(b1) | chain_joints(b2))
        if not J:
            continue
        lo, hi, qa = m.jnt_range[J, 0], m.jnt_range[J, 1], m.jnt_qposadr[J]

        def dist(q):
            d.qpos[:] = 0
            d.qpos[qa] = np.clip(q, lo, hi)
            mujoco.mj_kinematics(m, d)
            return pair_distance(gp)[0]

        S = lo + (hi - lo) * rng.random((a.samples, len(J)))
        v = np.array([dist(q) for q in S])
        cand = [(v[i], S[i]) for i in np.argsort(v)]
        if v.min() > -a.min_depth:                       # random samples never overlapped: local search
            close = v.min() < 0.05                       # rare overlaps hide here: search harder
            starts = list(np.argsort(v)[:12 if close else 4])
            if close:                                    # plus extra random starts
                starts += list(rng.integers(0, len(S), 8))
            for i in starts:
                r = minimize(dist, S[i], method="Powell", bounds=list(zip(lo, hi)),
                             options={"maxfev": 8000 if close else 3000})
                cand.append((float(r.fun), np.clip(r.x, lo, hi)))
                if r.fun < -a.min_depth and a.mode == "near":
                    break
            cand.sort(key=lambda c: c[0])
        closest = cand[0][0]
        touches = closest <= 0.0
        if a.mode == "touch":
            pool = [c for c in cand if c[0] < -a.min_depth]
        else:
            if touches:
                n_hidden += 1
                continue
            pool = [c for c in cand if c[0] < a.near_max]
        keep = []
        for dd, q in pool:                               # spread out in joint space
            if all(np.abs(q - k[1]).max() > 0.5 for k in keep):
                keep.append((dd, q))
            if len(keep) >= a.per_pair:
                break
        tag = " [excluded]" if is_excl else ""
        print(f"  {bname(b1):24s} {bname(b2):24s}{tag:11s} closest {closest * 1000:+8.1f} mm  kept {len(keep)}", flush=True)
        if keep:
            out.append({"body1": bname(b1), "body2": bname(b2), "excluded": is_excl,
                        "contype": [int(m.geom_contype[gp[0][0]]), int(m.geom_contype[gp[0][1]])],
                        "closest_mm": round(float(closest) * 1000, 1),
                        "poses": [{"dist_mm": round(float(dd) * 1000, 1),
                                   "q": {m.joint(J[k]).name: round(float(q[k]), 4) for k in range(len(J))}} for dd, q in keep]})
    if a.mode == "near":
        out.sort(key=lambda p: p["closest_mm"])
        print(f"hidden (touch at margin 0 in some pose): {n_hidden}")
    DATA.write_text(json.dumps({"scene": Path(a.scene).name, "mode": a.mode, "pairs": out}, indent=1))
    print(f"{len(out)} pairs, {sum(len(p['poses']) for p in out)} poses, {time.time() - t0:.0f} s -> {DATA.name}")


def browse():
    import mujoco.viewer
    data = json.loads(DATA.read_text())["pairs"]
    if not data:
        raise SystemExit("no pairs in " + DATA.name)
    pairs = mask_pairs()
    base_rgba = m.geom_rgba.copy()
    collide = np.array([bool(m.geom_contype[g] or m.geom_conaffinity[g]) and m.geom_type[g] != mujoco.mjtGeom.mjGEOM_PLANE for g in range(m.ngeom)])
    bid = lambda n: 0 if n == "world" else mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
    st = {"pair": 0, "pose": 0, "dirty": True}
    RED, BLUE = (1.0, 0.1, 0.1), (0.15, 0.35, 1.0)

    def style(p):
        b1, b2 = bid(p["body1"]), bid(p["body2"])
        for g in range(m.ngeom):
            if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_PLANE:
                continue
            b = m.geom_bodyid[g]
            if collide[g]:
                m.geom_group[g] = 0
                m.geom_rgba[g] = (*RED, 0.55) if b == b1 else (*BLUE, 0.55) if b == b2 else (0, 0, 0, 0)
            else:
                m.geom_rgba[g] = (*RED, 0.9) if b == b1 else (*BLUE, 0.9) if b == b2 else (*base_rgba[g][:3], 0.15)
        return pairs[tuple(sorted((b1, b2)))]

    def key(k):
        if k in (262, 263):                              # RIGHT / LEFT
            st["pose"] = (st["pose"] + (1 if k == 262 else -1)) % len(data[st["pair"]]["poses"])
            st["dirty"] = True
        elif k in (264, 265):                            # DOWN / UP
            st["pair"] = (st["pair"] + (1 if k == 264 else -1)) % len(data)
            st["pose"] = 0
            st["dirty"] = True

    yellow, white = np.array([1, 0.9, 0, 1], np.float32), np.array([1, 1, 1, 1], np.float32)
    with mujoco.viewer.launch_passive(m, d, key_callback=key) as v:
        with v.lock():
            v.opt.sitegroup[:] = 0
        gp = []
        while v.is_running():
            with v.lock():
                p = data[st["pair"]]
                if st["dirty"]:
                    gp = style(p)
                    d.qpos[:] = 0
                    for jn, q in p["poses"][st["pose"]]["q"].items():
                        d.qpos[m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, jn)]] = q
                mujoco.mj_forward(m, d)
                dist, ft = pair_distance(gp)
                scn = v.user_scn
                scn.ngeom = 0
                if ft is not None:
                    p1, p2 = ft[:3], ft[3:]
                    mid = (p1 + p2) / 2
                    mujoco.mjv_initGeom(scn.geoms[0], mujoco.mjtGeom.mjGEOM_ARROW, np.zeros(3), np.zeros(3), np.zeros(9), yellow)
                    mujoco.mjv_connector(scn.geoms[0], mujoco.mjtGeom.mjGEOM_ARROW, 0.012, mid + np.array([0, 0, 0.35]), mid + np.array([0, 0, 0.02]))
                    mujoco.mjv_initGeom(scn.geoms[1], mujoco.mjtGeom.mjGEOM_SPHERE, np.array([0.01, 0, 0]), p1, np.eye(3).flatten(), yellow)
                    mujoco.mjv_initGeom(scn.geoms[2], mujoco.mjtGeom.mjGEOM_SPHERE, np.array([0.01, 0, 0]), p2, np.eye(3).flatten(), yellow)
                    scn.ngeom = 3
                    if np.linalg.norm(p2 - p1) > 1e-4:
                        mujoco.mjv_initGeom(scn.geoms[3], mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.zeros(9), white)
                        mujoco.mjv_connector(scn.geoms[3], mujoco.mjtGeom.mjGEOM_CAPSULE, 0.003, p1, p2)
                        scn.ngeom = 4
                    if st["dirty"]:
                        v.cam.lookat[:] = mid
                        v.cam.distance = 0.9
                st["dirty"] = False
            v.set_texts((mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                         "list\npair\npose\ndistance\ngroups\n\nkeys",
                         f"{a.mode} ({'never touch, closest poses' if a.mode == 'near' else 'real overlaps'})\n"
                         f"{st['pair'] + 1}/{len(data)}  {p['body1']} (red) <-> {p['body2']} (blue)"
                         f"{'  [excluded]' if p.get('excluded') else ''}\n"
                         f"{st['pose'] + 1}/{len(p['poses'])}   (pair closest {p.get('closest_mm', p['poses'][0].get('dist_mm', 0)):+.1f} mm)\n"
                         f"{dist * 1000:+.1f} mm\n{p['contype'][0]} <-> {p['contype'][1]}\n\n"
                         "LEFT/RIGHT pose   UP/DOWN pair"))
            v.sync()
            time.sleep(1 / 30)


if a.scan:
    scan()
elif not DATA.exists():
    raise SystemExit(f"{DATA.name} missing -- run with: {a.mode} --scan")
else:
    browse()
