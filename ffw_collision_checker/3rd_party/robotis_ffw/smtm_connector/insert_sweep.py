"""Robustness sweep for the connector insertion.

Strategy is always the same:
  approach (tilted)  ->  small-end edge into the latch corner (WITH the error applied)
  ->  align edge to the true corner (error removed, still tilted)
  ->  collapse the big end to upright about the edge  ->  hold  ->  release weld.
The final target is always the mated pose; only the way in is perturbed.

Perturbations (applied at the corner, removed during "align"):
  dx, dy, dz   edge position error, mm       (+Y = out of the base, +Z = up)
  yaw, roll    extra rotation about Z / Y, deg (connector skewed / rolled)
  tilt         start tilt about X, deg (how far the big end leans out)
  lift         mm the pivot edge moves in Z mid-collapse; -0.6 (pressing the latch down) clears the horn plates

    python insert_sweep.py                 # one-at-a-time sweep of every parameter
    python insert_sweep.py --random 300    # random combinations
    python insert_sweep.py --grid          # small full grid of dx, dy, yaw, tilt
    python insert_sweep.py --view dx=1 yaw=3 lift=0.5   # watch one case
Results go to sweep_results.csv next to this file.
"""
import sys, os, csv, time, itertools, numpy as np, mujoco
from multiprocessing import Pool

HERE = os.path.dirname(os.path.abspath(__file__))
XML = os.path.join(HERE, 'insert_demo.xml')
MM = 1e-3
EDGE = np.array([0.0, 16.951, -9.65]) * MM          # pivot edge in the mated pose
NOMINAL = dict(dx=0.0, dy=0.0, dz=0.0, yaw=0.0, roll=0.0, tilt=30.0, lift=-0.6)
# phase end times (s)
T_APP, T_CORNER, T_ALIGN, T_COLLAPSE, T_RELEASE, T_END = 0.8, 1.4, 1.7, 2.9, 3.2, 3.9
# success criteria after release
TOL_POS_MM, TOL_ANG_DEG, TOL_LATCH_DEG = 0.2, 0.5, 1.0
JAM_N = 10.0            # peak push above this = jam (fails)

def sm(u): return 0.5 - 0.5 * np.cos(np.pi * np.clip(u, 0.0, 1.0))

def rot(axis, deg):
    a = np.radians(deg); c, s = np.cos(a), np.sin(a)
    return {'x': np.array([[1, 0, 0], [0, c, -s], [0, s, c]]),
            'y': np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]),
            'z': np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])}[axis]

def pose(p, t):
    """edge position (m) and rotation for parameters p at time t."""
    off = np.array([p['dx'], p['dy'], p['dz']])
    corner = np.array([0, 16.951, -9.65])
    if t < T_APP:                                   # approach: from outside/above to over the hook
        u = sm(t / T_APP)
        e = np.array([0, 32.0, 4.0]) + u * (np.array([0, 17.10, -2.5]) - np.array([0, 32.0, 4.0])) + off
        k_err, tilt, lift = 1.0, p['tilt'], 0.0
    elif t < T_CORNER:                              # small end down into the corner (with error)
        u = sm((t - T_APP) / (T_CORNER - T_APP))
        e = np.array([0, 17.10, -2.5]) + u * (corner - np.array([0, 17.10, -2.5])) + off
        k_err, tilt, lift = 1.0, p['tilt'], 0.0
    elif t < T_ALIGN:                               # align edge: remove the error, still tilted
        u = sm((t - T_CORNER) / (T_ALIGN - T_CORNER))
        e = corner + (1 - u) * off
        k_err, tilt, lift = 1 - u, p['tilt'], 0.0
    else:                                           # collapse big end about the edge, then hold
        u = sm((t - T_ALIGN) / (T_COLLAPSE - T_ALIGN))
        e = corner.astype(float)
        k_err, tilt, lift = 0.0, (1 - u) * p['tilt'], p['lift'] * np.sin(np.pi * u)
        e = e + np.array([0, 0, lift])
    R = rot('z', k_err * p['yaw']) @ rot('y', k_err * p['roll']) @ rot('x', -tilt)
    return e * MM, R

def body_pose(p, t):
    e, R = pose(p, t)
    q = np.zeros(4); mujoco.mju_mat2Quat(q, R.flatten())
    return e - R @ EDGE, q

def init(m, d, p):
    mujoco.mj_resetData(m, d)
    hj, fj = m.joint('latch_hinge'), m.joint('connector_free')
    d.qpos[hj.qposadr[0]] = m.jnt_range[hj.id][1]
    pos, q = body_pose(p, 0.0)
    a = fj.qposadr[0]; d.qpos[a:a + 3] = pos; d.qpos[a + 3:a + 7] = q
    d.mocap_pos[0], d.mocap_quat[0] = pos, q
    d.eq_active[:] = 1
    mujoco.mj_forward(m, d)

def step(m, d, p):
    if d.time < T_RELEASE:
        d.mocap_pos[0], d.mocap_quat[0] = body_pose(p, d.time)
    else:
        d.eq_active[m.equality('drive').id] = 0
    mujoco.mj_step(m, d)

_M = None
def run(p):
    global _M
    if _M is None: _M = mujoco.MjModel.from_xml_path(XML)
    m = _M; d = mujoco.MjData(m); p = {**NOMINAL, **p}
    init(m, d, p)
    conn = m.body('connector').id; eq = m.equality('drive').id
    hj = m.joint('latch_hinge'); fa = m.joint('connector_free').qposadr[0]
    plates = {m.geom('Col_base_07_Face91_hornL').id, m.geom('Col_base_08_Face91_hornR').id}
    f6 = np.zeros(6); pk = dict(drive=0.0, net=0.0, plate=0.0, pen=0.0, track=0.0); lat_min = 99.0
    while d.time < T_END:
        step(m, d, p)
        net = np.zeros(3); plate = 0.0
        for i in range(d.ncon):
            c = d.contact[i]; b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            if conn not in (b1, b2): continue
            mujoco.mj_contactForce(m, d, i, f6); fw = c.frame.reshape(3, 3).T @ f6[:3]
            net += fw if b2 == conn else -fw
            if c.geom1 in plates or c.geom2 in plates: plate += f6[0]
            pk['pen'] = min(pk['pen'], c.dist)
        rows = [j for j in range(d.nefc) if d.efc_type[j] == mujoco.mjtConstraint.mjCNSTR_EQUALITY and d.efc_id[j] == eq]
        if rows: pk['drive'] = max(pk['drive'], np.linalg.norm(d.efc_force[rows[:3]]))
        pk['net'] = max(pk['net'], np.linalg.norm(net)); pk['plate'] = max(pk['plate'], plate)
        if d.time < T_RELEASE:
            tp, _ = body_pose(p, d.time); pk['track'] = max(pk['track'], np.linalg.norm(d.qpos[fa:fa + 3] - tp))
        lat_min = min(lat_min, np.degrees(d.qpos[hj.qposadr[0]]))
        if not np.isfinite(d.qpos).all(): break
    pos_err = np.linalg.norm(d.qpos[fa:fa + 3]) / MM
    qc = d.qpos[fa + 3:fa + 7]; ang_err = np.degrees(2 * np.arccos(np.clip(abs(qc[0]), 0, 1)))
    latch = np.degrees(d.qpos[hj.qposadr[0]])
    ok = bool(np.isfinite(pos_err) and pos_err < TOL_POS_MM and ang_err < TOL_ANG_DEG and abs(latch) < TOL_LATCH_DEG and pk['drive'] < JAM_N)
    return dict(p, ok=ok, pos_err_mm=pos_err, ang_err_deg=ang_err, latch_deg=latch, latch_min_deg=lat_min,
                drive_N=pk['drive'], contact_net_N=pk['net'], plate_N=pk['plate'], pen_mm=pk['pen'] / MM,
                track_mm=pk['track'] / MM)

COLS = ['ok', 'dx', 'dy', 'dz', 'yaw', 'roll', 'tilt', 'lift', 'pos_err_mm', 'ang_err_deg', 'latch_deg',
        'latch_min_deg', 'drive_N', 'contact_net_N', 'plate_N', 'pen_mm', 'track_mm']

def table(rows):
    print('  ok  ' + ' '.join('%6s' % c[:6] for c in COLS[1:]))
    for r in rows:
        print('  %-3s ' % ('Y' if r['ok'] else 'NO') + ' '.join('%6.2f' % r[c] for c in COLS[1:]))

def save(rows, name='sweep_results.csv'):
    path = os.path.join(HERE, name)
    with open(path, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=COLS); w.writeheader()
        for r in rows: w.writerow({c: r[c] for c in COLS})
    print('saved', path)

def sweep_oat():
    ranges = dict(dx=[-2, -1, -0.5, 0.5, 1, 2], dy=[-0.5, -0.25, 0.25, 0.5, 1, 2], dz=[-0.3, -0.15, 0.25, 0.5, 1, 2],
                  yaw=[-5, -3, -1, 1, 3, 5], roll=[-5, -3, -1, 1, 3, 5], tilt=[10, 20, 25, 35, 40, 50], lift=[0.0, -0.3, -0.9, 0.5])
    cases = [{}] + [{k: v} for k, vs in ranges.items() for v in vs]
    return cases

def sweep_grid():
    return [dict(dx=a, dy=b, yaw=c, tilt=t) for a, b, c, t in
            itertools.product([-1, 0, 1], [-0.25, 0, 0.5], [-3, 0, 3], [20, 30, 40])]

def sweep_random(n, seed=0):
    rng = np.random.default_rng(seed)
    return [dict(dx=rng.uniform(-2, 2), dy=rng.uniform(-0.5, 1.5), dz=rng.uniform(-0.3, 1.5),
                 yaw=rng.uniform(-5, 5), roll=rng.uniform(-5, 5), tilt=rng.uniform(15, 45),
                 lift=rng.choice([0.0, -0.6])) for _ in range(n)]

def view(p):
    import mujoco.viewer
    p = {**NOMINAL, **p}; m = mujoco.MjModel.from_xml_path(XML); d = mujoco.MjData(m)
    with mujoco.viewer.launch_passive(m, d) as v:
        v.cam.azimuth, v.cam.elevation, v.cam.distance = -90.0, -30.0, 0.15; v.cam.lookat[:] = (0, 0.012, 0.002)
        while v.is_running():
            init(m, d, p); start = time.time()
            while v.is_running() and d.time < T_END + 0.5:
                while d.time < time.time() - start and d.time < T_END + 0.5: step(m, d, p)
                v.sync(); time.sleep(0.005)

if __name__ == '__main__':
    args = sys.argv[1:]
    kv = {a.split('=')[0]: float(a.split('=')[1]) for a in args if '=' in a}
    if '--view' in args: view(kv); sys.exit()
    if '--random' in args: cases = sweep_random(int(args[args.index('--random') + 1]))
    elif '--grid' in args: cases = sweep_grid()
    elif kv: cases = [kv]
    else: cases = sweep_oat()
    t0 = time.time()
    with Pool() as pool: rows = pool.map(run, cases)
    print('%d runs in %.1fs, %d succeeded' % (len(rows), time.time() - t0, sum(r['ok'] for r in rows)))
    table(rows) if len(rows) <= 60 else table([r for r in rows if not r['ok']][:40])
    save(rows)
