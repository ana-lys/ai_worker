#!/usr/bin/env python3
"""Randomised two-arm approach episodes around the current EE poses.

Centres (L0, R0): --left-centre / --right-centre positions (default: the
centres of the first runs) shifted by --y-shift (default -0.10 m), with the
orientations the EEs have when the script starts.

Each episode:
  start     (automatic) both arms to a random start: centre +- --start-pos
            (per axis, world frame, starts closer than --min-gap resampled)
            and +- --start-deg (per local axis); then waits for a key:
  Enter     auto full episode: mid, hold --mid-hold s, end, next episode
  m  mid    left SLOWLY to L0 +- --target-pos/--target-deg (in the left
            gripper frame); at the same time
            the right (faster) to the saved relative offset (--target JSON
            from ee_goal_override.py --save) applied to the LEFT EE's LIVE
            pose (+- --rel-pos/--rel-deg, default exact) -- then STOPS there, holding
            (the right keeps tracking the left's live pose); Enter / n: end
  n  end    right back to R0 +- --target-pos/--target-deg, left stays put,
            then the next episode starts
  q / Ctrl-C  quit (arms released)

Goals go to /quest/{left,right}/ee_target_pose (the solver's absolute input,
leashed per message, so each move is streamed along a smoothstep path); both
arms are on /spacemouse/{left,right}/external_hold while the script runs and
released (joy_hand re-bases on the achieved pose) on q / Ctrl-C.

    python3 ee_pair_episodes.py --target ~/ee_offset.json            # plan only
    python3 ee_pair_episodes.py --target ~/ee_offset.json --apply
"""
import argparse
import json
import select
import termios
import tty
import math
import os
import sys
import time

import numpy as np
import rclpy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ee_goal_override import Override, R_to_q, Rz, rot_angle, rpy_deg, slerp, spin_for  # noqa: E402


def rot_xyz(rx, ry, rz):
    cx, sx, cy, sy = math.cos(rx), math.sin(rx), math.cos(ry), math.sin(ry)
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    return Rz(rz) @ Ry @ Rx


def perturb(T, rng, pos_m, deg, local=False):
    """T with a uniform +-pos_m per world axis (local: per T's own axis) and +-deg per LOCAL axis."""
    out = T.copy()
    dp = rng.uniform(-pos_m, pos_m, 3)
    out[:3, 3] = T[:3, 3] + (T[:3, :3] @ dp if local else dp)
    a = np.radians(rng.uniform(-deg, deg, 3))
    out[:3, :3] = T[:3, :3] @ rot_xyz(*a)
    return out


def T_rel(offset):
    T = np.eye(4)
    T[:3, :3] = Rz(math.radians(offset['yaw_deg']))
    T[:3, 3] = offset['rel_pos_m']
    return T


def describe(name, T, ref):
    d = np.linalg.inv(ref) @ T
    r = rpy_deg(d[:3, :3])
    return (f'{name}: {1000 * np.linalg.norm(T[:3, 3] - ref[:3, 3]):5.1f} mm, '
            f'{math.degrees(rot_angle(d[:3, :3])):4.1f} deg from centre (rpy {r[0]:+.1f} {r[1]:+.1f} {r[2]:+.1f})')


class Keys:
    """Single-key reads from the terminal without Enter (cbreak mode)."""

    def __enter__(self):
        self.fd = sys.stdin.fileno()
        self.tty = os.isatty(self.fd)
        if self.tty:
            self.old = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)
        return self

    def __exit__(self, *exc):
        if self.tty:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)

    def get(self):
        if self.tty and select.select([sys.stdin], [], [], 0)[0]:
            return sys.stdin.read(1)
        return None


class Mover:
    def __init__(self, node, a):
        self.node, self.a = node, a

    def run(self, moves, hold=0.0):
        """moves: {side: (goal_fn() -> 4x4, vmax, wmax_deg)}, all streamed together
        until the slowest finishes, then held `hold` s. goal_fn is re-evaluated
        every tick (a goal relative to the other arm follows its live pose)."""
        node = self.node
        start = {s: node.T(s)[0] for s in moves}
        dur = 0.5
        for s, (fn, v, w) in moves.items():
            G, T0 = fn(), start[s]
            dur = max(dur, np.linalg.norm(G[:3, 3] - T0[:3, 3]) / v,
                      math.degrees(rot_angle(G[:3, :3] @ T0[:3, :3].T)) / w)
        t0 = time.monotonic()
        while True:
            t = time.monotonic() - t0
            for s, (fn, v, w) in moves.items():
                G, T0 = fn(), start[s]
                # each arm on its own clock: the faster one arrives first and waits
                ds = max(0.5, np.linalg.norm(G[:3, 3] - T0[:3, 3]) / v,
                         math.degrees(rot_angle(G[:3, :3] @ T0[:3, :3].T)) / w)
                u = min(1.0, t / ds)
                k = u * u * (3 - 2 * u)
                q = slerp(R_to_q(T0[:3, :3]), R_to_q(G[:3, :3]), k)
                node.send(s, T0[:3, 3] + k * (G[:3, 3] - T0[:3, 3]), q)
            node.hold(True)
            spin_for(node, 1 / 30)
            if t > dur + hold:
                return dur

    def hold_until(self, goals, keys, accept):
        """Keep streaming the final goals (live goal_fns re-evaluated) and the
        external hold until one of `accept` is pressed; returns that key."""
        node = self.node
        while True:
            for s, fn in goals.items():
                G = fn()
                node.send(s, G[:3, 3], R_to_q(G[:3, :3]))
            node.hold(True)
            spin_for(node, 1 / 30)
            k = keys.get()
            if k in accept:
                return k
            if k == 'q':
                raise KeyboardInterrupt


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--target', required=True, help='relative offset JSON (ee_goal_override.py --save)')
    ap.add_argument('--apply', action='store_true', help='move (default: print one sampled episode)')
    ap.add_argument('--start-pos', type=float, default=0.10, help='start pose +- per axis [m]')
    ap.add_argument('--start-deg', type=float, default=10.0, help='start pose +- per local axis [deg]')
    ap.add_argument('--target-pos', type=float, default=0.02, help='target/retreat +- per axis [m]')
    ap.add_argument('--target-deg', type=float, default=2.0, help='target/retreat +- per local axis [deg]')
    ap.add_argument('--rel-pos', type=float, default=0.0,
                    help='right noise on the relative offset +- per axis [m] (default 0: exact)')
    ap.add_argument('--rel-deg', type=float, default=0.0, help='right noise on the relative offset [deg]')
    ap.add_argument('--right-v', type=float, default=0.02, help='right arm path speed [m/s]')
    ap.add_argument('--right-w', type=float, default=10.0, help='right arm angular speed [deg/s]')
    ap.add_argument('--left-v', type=float, default=0.01, help='left arm path speed [m/s] (slow)')
    ap.add_argument('--left-w', type=float, default=5.0, help='left arm angular speed [deg/s]')
    ap.add_argument('--left-centre', type=float, nargs=3, default=[0.497, 0.106, 0.791],
                    metavar=('X', 'Y', 'Z'), help='left centre before --y-shift [m]')
    ap.add_argument('--right-centre', type=float, nargs=3, default=[0.392, -0.116, 0.776],
                    metavar=('X', 'Y', 'Z'), help='right centre before --y-shift [m]')
    ap.add_argument('--y-shift', type=float, default=-0.10, help='added to both centres in y [m]')
    ap.add_argument('--min-gap', type=float, default=0.15, help='resample starts closer than this [m]')
    ap.add_argument('--mid-hold', type=float, default=1.0, help='Enter: hold at the mid point [s]')
    ap.add_argument('--seed', type=int, default=None)
    a = ap.parse_args()
    with open(os.path.expanduser(a.target)) as fh:
        off = json.load(fh)
    if off.get('ref', 'left') != 'left':
        sys.exit('this script expects an offset of the RIGHT EE in the LEFT EE frame (--ref left)')
    Toff = T_rel(off)
    rng = np.random.default_rng(a.seed)

    rclpy.init()
    node = Override()
    t0 = time.monotonic()
    while len(node.pose) < 2 and time.monotonic() - t0 < 5:
        rclpy.spin_once(node, timeout_sec=0.05)
    if len(node.pose) < 2:
        sys.exit('no /ik_solver/achieved_ee_pose_{l,r} -- is ffw_ik_solver_teleop running?')
    L0, R0 = node.T('l')[0], node.T('r')[0]
    L0[:3, 3] = np.array(a.left_centre) + [0.0, a.y_shift, 0.0]
    R0[:3, 3] = np.array(a.right_centre) + [0.0, a.y_shift, 0.0]
    print(f'centres captured: L0 {np.round(L0[:3, 3], 3)}  R0 {np.round(R0[:3, 3], 3)}')
    print(f'offset: R = L x [{1000 * np.array(off["rel_pos_m"]).round(4)} mm, Rz {off["yaw_deg"]:+.1f} deg]')
    mv = Mover(node, a)
    ep = 0
    keys = Keys().__enter__()
    try:
        while True:
            ep += 1
            while True:
                Ls = perturb(L0, rng, a.start_pos, a.start_deg)
                Rs = perturb(R0, rng, a.start_pos, a.start_deg)
                if np.linalg.norm(Ls[:3, 3] - Rs[:3, 3]) >= a.min_gap:
                    break
            Lt = perturb(L0, rng, a.target_pos, a.target_deg, local=True)
            noise = perturb(np.eye(4), rng, a.rel_pos, a.rel_deg, local=True)
            Rb = perturb(R0, rng, a.target_pos, a.target_deg, local=True)
            print(f'\n=== episode {ep}')
            print('  start   ' + describe('L', Ls, L0) + ' | ' + describe('R', Rs, R0))
            print('  target  ' + describe('L', Lt, L0) + ' | R = live L x offset x noise '
                  f'({1000 * np.linalg.norm(noise[:3, 3]):.1f} mm, '
                  f'{math.degrees(rot_angle(noise[:3, :3])):.1f} deg)')
            print('  retreat ' + describe('R', Rb, R0) + ' | L stays')
            if not a.apply:
                print('plan only -- add --apply to move')
                break
            node.hold(True, force=True)
            spin_for(node, 0.3)
            d = mv.run({'l': (lambda: Ls, a.right_v, a.right_w), 'r': (lambda: Rs, a.right_v, a.right_w)})
            print(f'  start reached ({d:.1f} s) -- Enter: auto full, m: mid, n: end, q: quit')
            k = mv.hold_until({'l': lambda: Ls, 'r': lambda: Rs}, keys, ('\n', '\r', 'm', 'n'))
            if k != 'n':
                r_goal = lambda: node.T('l')[0] @ Toff @ noise  # noqa: E731
                d = mv.run({'l': (lambda: Lt, a.left_v, a.left_w), 'r': (r_goal, a.right_v, a.right_w)},
                           hold=a.mid_hold if k != 'm' else 0.5)
                Lr, Rr = node.T('l')[0], node.T('r')[0]
                rel = np.linalg.inv(Lr) @ Rr
                want = Toff @ noise
                print(f'  mid ({d:.1f} s): R vs wanted relative pose '
                      f'{1000 * np.linalg.norm(rel[:3, 3] - want[:3, 3]):.1f} mm, '
                      f'{math.degrees(rot_angle(rel[:3, :3] @ want[:3, :3].T)):.2f} deg')
                if k == 'm':
                    print('  holding -- Enter / n: end, q: quit')
                    mv.hold_until({'l': lambda: Lt, 'r': r_goal}, keys, ('\n', '\r', 'n'))
            Lhold = node.T('l')[0]
            d = mv.run({'l': (lambda: Lhold, a.left_v, a.left_w), 'r': (lambda: Rb, a.right_v, a.right_w)})
            print(f'  end: right back near its centre ({d:.1f} s)')
    except (KeyboardInterrupt, EOFError):
        print('\nstopped')
    finally:
        keys.__exit__()
        for _ in range(3):
            node.hold(False)
            spin_for(node, 0.05)
        print('released both arms (external_hold off)')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
