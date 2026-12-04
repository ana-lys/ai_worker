#!/usr/bin/env python3
"""Find where a "wiggle does nothing, then it suddenly moves" dead zone sits in
the SpaceMouse -> mapper goal -> leashed target -> IK -> joint command ->
measured joint chain (bag from record.sh).

Dead band per hop: every time a stage's INPUT reverses direction, how far the
input travels before that stage's OUTPUT starts following in the new
direction. A healthy hop shows ~0; the hop with the dead zone shows a clear
band (backlash / stiction / a solver tolerance / a leash rebase).

  analyze.py <bag_dir> [--arm right|left] [--out plot.png]

Prints a table per hop and writes a plot: SpaceMouse axes, the EE pose chain
(goal / target / IK) per axis, and commanded vs measured for each arm joint.
"""
import argparse
import os
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def read_bag(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    out = {}
    while reader.has_next():
        topic, data, t = reader.read_next()
        out.setdefault(topic, []).append((t * 1e-9, deserialize_message(data, get_message(types[topic]))))
    return out


def poses(msgs):
    if not msgs:
        return None, None
    t = np.array([m[0] for m in msgs])
    p = np.array([[m[1].pose.position.x, m[1].pose.position.y, m[1].pose.position.z] for m in msgs])
    return t, p


def reversal_deadband(t_in, x_in, t_out, x_out, in_min, out_min):
    """Per input direction reversal: input travel until the output moves
    out_min in the new direction. Returns arrays (deadband, delay_s)."""
    if t_in is None or t_out is None or len(t_in) < 5 or len(t_out) < 5:
        return np.array([]), np.array([])
    y = np.interp(t_in, t_out, x_out)
    # input turning points, with hysteresis in_min so sub-in_min jitter is ignored
    turns, direction, ext_i = [], 0, 0
    for i in range(1, len(x_in)):
        if direction == 0:
            if abs(x_in[i] - x_in[0]) > in_min:
                direction, ext_i = (1 if x_in[i] > x_in[0] else -1), i
        elif direction == 1:
            if x_in[i] > x_in[ext_i]:
                ext_i = i
            elif x_in[ext_i] - x_in[i] > in_min:
                turns.append((ext_i, -1))
                direction, ext_i = -1, i
        else:
            if x_in[i] < x_in[ext_i]:
                ext_i = i
            elif x_in[i] - x_in[ext_i] > in_min:
                turns.append((ext_i, +1))
                direction, ext_i = 1, i
    bands, delays = [], []
    for k, (i0, sgn) in enumerate(turns):
        i_end = turns[k + 1][0] if k + 1 < len(turns) else len(x_in) - 1
        seg = sgn * y[i0:i_end + 1]
        # measure from where the OUTPUT turned (it may coast on in the old direction)
        moved = np.nonzero(seg - np.minimum.accumulate(seg) > out_min)[0]
        if len(moved):
            j = i0 + moved[0]
            bands.append(abs(x_in[j] - x_in[i0]))
            delays.append(t_in[j] - t_in[i0])
    return np.array(bands), np.array(delays)


def joint_series(msgs, names):
    """{name: (t, q)} from JointState or JointTrajectory messages."""
    out = {n: ([], []) for n in names}
    for t, m in msgs:
        if hasattr(m, 'points'):  # JointTrajectory
            if not m.points:
                continue
            jn, pos = m.joint_names, m.points[0].positions
        else:
            jn, pos = m.name, m.position
        for n, q in zip(jn, pos):
            if n in out:
                out[n][0].append(t)
                out[n][1].append(q)
    return {n: (np.array(a), np.array(b)) for n, (a, b) in out.items() if len(a) > 2}


def fmt(b, d, unit, scale):
    if len(b) == 0:
        return f'{"-":>8} {"-":>8} {"-":>8}  n=0'
    return f'{np.median(b) * scale:8.2f} {np.percentile(b, 90) * scale:8.2f} {np.median(d) * 1e3:8.0f}  n={len(b)}  [{unit}]'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--arm', default='right', choices=['right', 'left'])
    ap.add_argument('--out')
    a = ap.parse_args()
    s = a.arm[0]
    B = read_bag(a.bag)
    print('topics:', ', '.join(f'{k.split("/")[-1] if "joint_trajectory" not in k else k}={len(v)}' for k, v in sorted(B.items())))

    goal_msgs = B.get(f'/spacemouse/{a.arm}/ee_target_pose') or B.get(f'/teleop_core/{a.arm}/ee_goal')
    tg, pg = poses(goal_msgs)
    tt, pt = poses(B.get(f'/ik_solver/target_ee_pose_{s}'))
    ta, pa = poses(B.get(f'/ik_solver/achieved_ee_pose_{s}'))
    names = [f'arm_{s}_joint{i}' for i in range(1, 8)]
    cmd = joint_series(B.get(f'/leader/joystick_controller_{a.arm}/joint_trajectory', []), names)
    meas = joint_series(B.get('/joint_states', []), names)

    IN_M, OUT_M = 0.001, 0.0002          # pose: reversal >1 mm counts, output must move 0.2 mm
    IN_Q, OUT_Q = np.radians(0.2), np.radians(0.03)   # joints: reversal >0.2 deg, output 0.03 deg
    print(f'\n== {a.arm} arm: dead band at each hop (median / p90 of input travel before the output follows, '
          f'median delay ms)')
    print(f'{"hop":34s} {"median":>8} {"p90":>8} {"delay":>8}')
    for label, (ti, xi), (to, xo) in [('goal -> leashed target', (tg, pg), (tt, pt)),
                                      ('leashed target -> IK achieved', (tt, pt), (ta, pa))]:
        for ax, axn in enumerate('xyz'):
            if xi is None or xo is None:
                print(f'{label + " " + axn:34s} missing topic')
                continue
            b, d = reversal_deadband(ti, xi[:, ax], to, xo[:, ax], IN_M, OUT_M)
            print(f'{label + " " + axn:34s} {fmt(b, d, "mm", 1e3)}')
    for n in names:
        if n in cmd and n in meas:
            b, d = reversal_deadband(*cmd[n], *meas[n], IN_Q, OUT_Q)
            print(f'{"command -> measured " + n.split("_")[-1]:34s} {fmt(b, d, "deg", np.degrees(1))}')
        else:
            print(f'{"command -> measured " + n.split("_")[-1]:34s} missing ({"cmd" if n not in cmd else "joint_states"})')

    # ---------------------------------------------------------------- plot
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    t0 = min(x[0] for x in [tg, tt, ta] + [v[0] for v in meas.values()] if x is not None and len(x))
    fig, axs = plt.subplots(11, 1, figsize=(14, 30), sharex=True)
    joy = B.get(f'/{a.arm}/joy', [])
    if joy:
        tj = np.array([m[0] for m in joy]) - t0
        ax_ = np.array([list(m[1].axes[:6]) + [0] * (6 - len(m[1].axes[:6])) for m in joy])
        for i, lab in enumerate(['ax0', 'ax1', 'ax2', 'ax3', 'ax4', 'ax5']):
            axs[0].plot(tj, ax_[:, i], lw=0.8, label=lab)
        axs[0].legend(ncol=6, fontsize=7)
    axs[0].set_ylabel('SpaceMouse axes')
    for i, axn in enumerate('xyz'):
        for (t, p), lab, st in [((tg, pg), 'goal', '-'), ((tt, pt), 'leashed target', '--'), ((ta, pa), 'IK achieved', '-')]:
            if t is not None:
                axs[1 + i].plot(t - t0, (p[:, i] - p[0, i]) * 1e3, st, lw=0.9, label=lab)
        axs[1 + i].set_ylabel(f'EE {axn} [mm]')
        axs[1 + i].legend(fontsize=7)
    for k, n in enumerate(names):
        ax = axs[4 + k]
        ref = None
        for ser, lab in [(cmd, 'command'), (meas, 'measured')]:
            if n in ser:
                t, q = ser[n]
                ref = q[0] if ref is None else ref
                ax.plot(t - t0, np.degrees(q - ref), lw=0.9, label=lab, drawstyle='steps-post' if lab == 'command' else 'default')
        ax.set_ylabel(f'{n.split("_")[-1]} [deg]')
        ax.legend(fontsize=7)
    axs[-1].set_xlabel('time [s]')
    fig.tight_layout()
    out = a.out or os.path.join(a.bag, f'chain_{a.arm}.png')
    fig.savefig(out, dpi=90)
    print(f'\nplot: {out}')


if __name__ == '__main__':
    sys.exit(main())
