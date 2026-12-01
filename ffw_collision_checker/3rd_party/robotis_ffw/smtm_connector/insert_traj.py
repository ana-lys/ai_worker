"""Connector insertion trajectory: small end into the latch corner, then rotate the big end in.

    python insert_traj.py            # headless run + report
    python insert_traj.py --view     # play it in the MuJoCo viewer (loops, slowed down)

Insertion direction is -Y (toward the back pillar). Pivot = front-bottom edge of the
connector's lower block (Col_conn_02): Y 16.951, Z -9.65 mm in the mated pose.
"""
import sys, time, numpy as np, mujoco

XML = __file__.rsplit('/', 1)[0] + '/insert_demo.xml'
MM = 1e-3
EDGE = np.array([0.0, 16.951, -9.65]) * MM       # pivot edge (connector frame == mated world frame)
TILT0 = -30.0                                     # deg about X; negative = big end leaning out (+Y)
SLOW = 1.0                                        # viewer slow-motion factor (1 = real time)
CAM = dict(azimuth=-90.0, elevation=-30.0, distance=0.15, lookat=(0.0, 0.012, 0.002))  # from the insertion (+Y) side

# keyframes: (time s, edge position mm, tilt deg)
KEYS = [
    (0.00, (0, 32.0, 4.0),      TILT0),   # start: outside, in front and above
    (0.80, (0, 17.10, -2.5),    TILT0),   # edge over the hook, just behind its inner face
    (1.40, (0, 16.951, -9.65),  TILT0),   # shove small end down into the corner under the latch
    (2.60, (0, 16.951, -9.65),  0.0),     # push big end in: rotate about the edge to upright
    (2.90, (0, 16.951, -9.65),  0.0),     # hold
]
T_RELEASE, T_END = 2.90, 3.60

def smooth(u): return 0.5 - 0.5 * np.cos(np.pi * np.clip(u, 0, 1))

def target(t):
    for (t0, e0, a0), (t1, e1, a1) in zip(KEYS, KEYS[1:]):
        if t <= t1:
            u = smooth((t - t0) / (t1 - t0)); break
    else:
        (t0, e0, a0), (t1, e1, a1), u = KEYS[-2], KEYS[-1], 1.0
    e = (np.array(e0) + u * (np.array(e1) - np.array(e0))) * MM
    a = np.radians(a0 + u * (a1 - a0))
    q = np.array([np.cos(a / 2), np.sin(a / 2), 0, 0])
    R = np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
    pos = e - R @ EDGE                               # body origin so that the edge sits at e
    return pos, q

def init(m, d):
    mujoco.mj_resetData(m, d)
    hinge = m.joint('latch_hinge'); free = m.joint('connector_free')
    d.qpos[hinge.qposadr[0]] = m.jnt_range[hinge.id][1]      # latch at its rest stop (no connector)
    pos, q = target(0.0)
    d.qpos[free.qposadr[0]:free.qposadr[0] + 3] = pos; d.qpos[free.qposadr[0] + 3:free.qposadr[0] + 7] = q
    d.mocap_pos[0], d.mocap_quat[0] = pos, q
    d.eq_active[:] = 1
    mujoco.mj_forward(m, d)
    return hinge, free

def setup():
    m = mujoco.MjModel.from_xml_path(XML); d = mujoco.MjData(m)
    hinge, free = init(m, d)
    return m, d, hinge, free

def step(m, d):
    if d.time < T_RELEASE:
        d.mocap_pos[0], d.mocap_quat[0] = target(d.time)
    else:
        d.eq_active[m.equality('drive').id] = 0                  # let go: only latch + base hold it
    mujoco.mj_step(m, d)

def report():
    m, d, hinge, free = setup()
    conn = m.body('connector').id; f6 = np.zeros(6)
    rows = []; lat_min = 99; pen = 0; worst = None
    while d.time < T_END:
        step(m, d)
        lat = np.degrees(d.qpos[hinge.qposadr[0]]); lat_min = min(lat_min, lat)
        Fc = 0.0
        for i in range(d.ncon):
            c = d.contact[i]
            if conn in (m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]):
                mujoco.mj_contactForce(m, d, i, f6); Fc += f6[0]
                if c.dist < pen: pen = c.dist; worst = (m.geom(c.geom1).name, m.geom(c.geom2).name, round(d.time, 3))
        if abs(d.time % 0.1) < m.opt.timestep / 2 or abs(d.time % 0.1 - 0.1) < m.opt.timestep / 2:
            p = d.qpos[free.qposadr[0]:free.qposadr[0] + 3] / MM; tp, _ = target(min(d.time, T_RELEASE))
            qc = d.qpos[free.qposadr[0] + 3:free.qposadr[0] + 7]
            tilt = np.degrees(2 * np.arctan2(qc[1], qc[0]))
            rows.append((d.time, tilt, np.linalg.norm(p - tp / MM), lat, Fc))
    print(' t(s)  conn_tilt(deg)  track_err(mm)  latch(deg)  contact_F_on_conn(N)')
    for r in rows: print(' %.2f   %7.2f         %6.3f        %6.2f      %7.3f' % r)
    p = d.qpos[free.qposadr[0]:free.qposadr[0] + 3] / MM; qc = d.qpos[free.qposadr[0] + 3:free.qposadr[0] + 7]
    print('latch opened to min %.2f deg during insertion' % lat_min)
    print('worst penetration %.3f mm  %s' % (pen / MM, worst))
    print('FINAL after release: connector offset from mated pose %s mm, tilt %.3f deg, latch %.3f deg' % (
        np.round(p, 3), np.degrees(2 * np.arctan2(qc[1], qc[0])), np.degrees(d.qpos[hinge.qposadr[0]])))

def view():
    import mujoco.viewer
    m, d, hinge, free = setup()
    with mujoco.viewer.launch_passive(m, d) as v:
        v.cam.azimuth, v.cam.elevation, v.cam.distance = CAM['azimuth'], CAM['elevation'], CAM['distance']
        v.cam.lookat[:] = CAM['lookat']
        while v.is_running():
            init(m, d); start = time.time()
            while v.is_running() and d.time < T_END + 0.5:
                while d.time < (time.time() - start) / SLOW and d.time < T_END + 0.5:
                    step(m, d)
                v.sync(); time.sleep(0.005)

if __name__ == '__main__':
    view() if '--view' in sys.argv else report()
