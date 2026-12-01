#!/usr/bin/env python3
"""Randomised right -> left -> right handover episodes.

Centres, random starts, the left's mid target and the right's exact relative
offset (--target JSON from ee_goal_override.py --save) are as in
ee_pair_episodes.py.

Before the first episode, lift_joint must be within --lift-tol of --lift (the
lift every recording is made at). If it is not: unlock it in the IK solve
(/teleop_locks, as ik_solver_cli), ramp it to --lift over the solver's qpos
rail at --lift-speed (asks first unless --yes), lock it again. A lift that is
already there but unlocked is just locked. Plan-only mode only reports.

Each episode:

  1. start    both arms to a random start; right gripper CLOSED, left OPEN
  2. mid      left slowly to L0 +- --target-pos/--target-deg (left gripper
              frame), right to the saved offset on the left's live pose
  3. handover left gripper closes, then the right opens
  4. side     right moves --side-dist along its own --side-axis (default -y:
              to the right of the right gripper frame), left stays
  5. you      both arms released to the SpaceMouse (buttons drive the grippers)
     Enter    right gripper closes, then the left opens
  6. back     both arms back to their centres, released to the SpaceMouse
     Enter    next episode (one episode per Enter)
  q / Ctrl-C  quit (arms released, grippers left where they are)

Every episode (start .. back, your SpaceMouse part included) is recorded by
ee_episode_recorder.py into --record-dir/episode_NNNN/: state.csv (joint
states + EE poses + gripper commands + phase at --record-hz) and one mp4 per
camera (head D435/OAK-D, left + right wrist D405 from their UDP ports -- the
unified receiver must not be running). --no-record disables it.

Grippers are commanded through the solver's absolute Quest path: while the
script owns a gripper it publishes /quest/<arm>/state TRACK and
/quest/<arm>/trigger (1 = closed, 0 = open); handing back publishes CTRL, so
the SpaceMouse buttons resume from the current gripper position.

    python3 ee_handover_episodes.py --target ~/ee_offset.json            # plan only
    python3 ee_handover_episodes.py --target ~/ee_offset.json --apply
"""
import argparse
import json
import math
import os
import re
import sys
import time

import numpy as np
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32, String
from std_srvs.srv import Trigger

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ee_goal_override import Override, rot_angle, spin_for  # noqa: E402
from ee_pair_episodes import Keys, Mover, T_rel, describe, perturb  # noqa: E402

ARM = {'l': 'left', 'r': 'right'}
AXIS = {'x': 0, 'y': 1, 'z': 2}
RAIL_DT = 0.01                                # qpos rail stream period [s]


class Hand(Override):
    """Override + gripper ownership: re-published with every hold() tick."""

    def __init__(self):
        super().__init__()
        self.grip = {'l': None, 'r': None}   # None: SpaceMouse owns it
        self.phase = 'idle'
        self.js_msg = None
        self.create_subscription(JointState, '/joint_states', lambda m: setattr(self, 'js_msg', m), 20)
        self.state_pub = {s: self.create_publisher(String, f'/quest/{ARM[s]}/state', 10) for s in 'lr'}
        self.trig_pub = {s: self.create_publisher(Float32, f'/quest/{ARM[s]}/trigger', 10) for s in 'lr'}
        self.locks_pub = self.create_publisher(String, '/teleop_locks', 10)
        self.goal_source_pub = self.create_publisher(String, '/teleop_goal_source', 10)
        self.rail_pub = self.create_publisher(JointState, '/qpos_rail', 10)
        self.list_joints = self.create_client(Trigger, '/ik_solver/list_joints')

    def joint(self, name):
        m = self.js_msg
        return None if m is None or name not in m.name else m.position[list(m.name).index(name)]

    def solver_joints(self, timeout=3.0):
        """{joint: hard-locked} from /ik_solver/list_joints (ik_solver_cli's source), None if no answer."""
        if not self.list_joints.wait_for_service(timeout_sec=timeout):
            return None
        fut = self.list_joints.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        if not fut.done():
            return None
        out = {}
        for line in fut.result().message.splitlines():
            m = re.match(r'\s*\[\d+\]\s*\[(.*?)\]\s*(\S+)\s*$', line)
            if m:
                out[m.group(2)] = m.group(1).strip() == 'LOCKED'
        return out

    def set_locked(self, name, locked):
        """Hard lock / unlock a joint in the IK solve; /teleop_locks toggles, so publish
        only when the state differs. Returns the state after, None if unknown."""
        st = self.solver_joints()
        if st is None or name not in st:
            return None
        if st[name] != locked:
            self.locks_pub.publish(String(data=name))
            for _ in range(20):
                spin_for(self, 0.05)
                st = self.solver_joints()
                if st and st.get(name) == locked:
                    break
        return st.get(name) if st else None

    def move_lift(self, target, speed, tol):
        """Ramp the real lift to `target` over the solver's qpos rail (every other
        solver joint streamed at its current position), then back to goal source
        "ee" (the solver resyncs to the real joints). Returns the final lift."""
        names = list(self.solver_joints() or {})
        spin_for(self, 0.2)
        m = self.js_msg
        now = dict(zip(m.name, m.position)) if m else {}
        if not names or 'lift_joint' not in names or any(n not in now for n in names):
            print('  move_lift: no solver joint list / joint states; lift not moved')
            return None
        hold = {n: now[n] for n in names}
        lift0 = now['lift_joint']
        n_steps = max(1, int(math.ceil(abs(target - lift0) / speed / RAIL_DT)))
        print(f'  lift {lift0:+.4f} -> {target:+.4f} m over {n_steps * RAIL_DT:.1f} s (qpos rail)')

        def send(v):
            hold['lift_joint'] = v
            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name = list(hold)
            js.position = [float(x) for x in hold.values()]
            self.rail_pub.publish(js)

        try:
            send(lift0)
            self.goal_source_pub.publish(String(data='rail'))
            for k in range(1, n_steps + 1):
                t0 = time.monotonic()
                send(lift0 + (target - lift0) * k / n_steps)
                self.hold(True)                      # rate-limited re-send (joy_hand stays silent)
                rclpy.spin_once(self, timeout_sec=0.0)
                time.sleep(max(0.0, RAIL_DT - (time.monotonic() - t0)))
            t_end = time.monotonic() + 10.0          # keep streaming until the real lift is there
            while time.monotonic() < t_end and abs(self.joint('lift_joint') - target) > tol:
                send(target)
                self.hold(True)
                spin_for(self, RAIL_DT)
            for _ in range(50):                      # 0.5 s more at the target
                send(target)
                spin_for(self, RAIL_DT)
        finally:
            self.goal_source_pub.publish(String(data='ee'))
            spin_for(self, 1.0)                      # solver resyncs to the real joints
        return self.joint('lift_joint')


    def hold(self, on, force=False):
        super().hold(on, force)
        for s, v in self.grip.items():
            if v is not None:
                self.state_pub[s].publish(String(data='TRACK'))
                self.trig_pub[s].publish(Float32(data=float(v)))

    def release_grippers(self):
        self.grip = {'l': None, 'r': None}
        for _ in range(3):
            for s in 'lr':
                self.state_pub[s].publish(String(data='CTRL'))
            spin_for(self, 0.05)


def check_lift(node, a):
    """True when lift_joint is at a.lift (within a.lift_tol) and hard-locked in the IK."""
    t0 = time.monotonic()
    while node.joint('lift_joint') is None and time.monotonic() - t0 < 10.0:   # first msg can take ~3 s (discovery)
        rclpy.spin_once(node, timeout_sec=0.05)
    lift = node.joint('lift_joint')
    st = node.solver_joints()
    if lift is None or st is None or 'lift_joint' not in st:
        print(f'lift check: no lift_joint in /joint_states ({lift}) or /ik_solver/list_joints ({None if st is None else len(st)})')
        return False
    off = lift - a.lift
    ok, locked = abs(off) <= a.lift_tol, st['lift_joint']
    print(f'lift {lift:+.4f} m (target {a.lift:+.4f}, {1000 * off:+.1f} mm, tol {1000 * a.lift_tol:.1f}), '
          f'{"LOCKED" if locked else "free"} in the IK')
    if not a.apply:
        if not (ok and locked):
            print('  plan only: --apply would ' + ('unlock, move and re-lock the lift' if not ok else 'lock the lift'))
        return ok and locked
    if not ok:
        if not a.yes and input(f'Move the lift {lift:+.4f} -> {a.lift:+.4f} m? Both arms move '
                               f'{100 * abs(off):.1f} cm with it; check the space is clear. [y/N] '
                               ).strip().lower() != 'y':
            print('lift not moved')
            return False
        node.hold(True, force=True)                  # SpaceMouse silent while the rail drives
        if node.set_locked('lift_joint', False) is not False:
            print('could not unlock lift_joint in the IK')
            return False
        print('  lift_joint unlocked')
        lift = node.move_lift(a.lift, a.lift_speed, a.lift_tol)
        for _ in range(3):
            node.hold(False)
            spin_for(node, 0.05)
        if lift is None or abs(lift - a.lift) > a.lift_tol:
            print(f'lift did not reach the target (now {lift}); re-locking where it is')
            node.set_locked('lift_joint', True)
            return False
    if node.set_locked('lift_joint', True) is not True:
        print('could not lock lift_joint in the IK')
        return False
    print(f'lift {node.joint("lift_joint"):+.4f} m, LOCKED in the IK')
    return True


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--target', required=True, help='relative offset JSON (ee_goal_override.py --save)')
    ap.add_argument('--apply', action='store_true', help='move (default: print one sampled episode)')
    ap.add_argument('--left-centre', type=float, nargs=3, default=[0.497, 0.106, 0.791], metavar=('X', 'Y', 'Z'))
    ap.add_argument('--right-centre', type=float, nargs=3, default=[0.392, -0.116, 0.776], metavar=('X', 'Y', 'Z'))
    ap.add_argument('--y-shift', type=float, default=-0.10, help='added to both centres in y [m]')
    ap.add_argument('--start-pos', type=float, default=0.10, help='start pose +- per world axis [m]')
    ap.add_argument('--start-deg', type=float, default=10.0, help='start pose +- per local axis [deg]')
    ap.add_argument('--min-gap', type=float, default=0.15, help='resample starts closer than this [m]')
    ap.add_argument('--target-pos', type=float, default=0.02, help='left mid +- per local axis [m]')
    ap.add_argument('--target-deg', type=float, default=2.0, help='left mid +- per local axis [deg]')
    ap.add_argument('--side-axis', default='-y', help='right gripper local axis to slide along after release')
    ap.add_argument('--side-dist', type=float, default=0.10, help='slide distance [m]')
    ap.add_argument('--grip-wait', type=float, default=1.5, help='wait after each gripper command [s]')
    ap.add_argument('--right-v', type=float, default=0.06)
    ap.add_argument('--right-w', type=float, default=30.0)
    ap.add_argument('--left-v', type=float, default=0.03)
    ap.add_argument('--left-w', type=float, default=15.0)
    ap.add_argument('--seed', type=int, default=None)
    ap.add_argument('--lift', type=float, default=-0.2353,
                    help='lift_joint every episode runs at [m] (~/ee_centre_mid.json, 2026-10-12)')
    ap.add_argument('--lift-tol', type=float, default=0.003, help='lift check tolerance [m]')
    ap.add_argument('--lift-speed', type=float, default=0.02, help='lift ramp when correcting [m/s]')
    ap.add_argument('--yes', action='store_true', help='move the lift without asking')
    ap.add_argument('--record-dir', default='~/robotis_ws/records/handover')
    ap.add_argument('--record-hz', type=float, default=30.0)
    ap.add_argument('--wrist-codec', default='mjpeg', help='wrist D405 stream codec (must match streamer d405_codec, default mjpeg)')
    ap.add_argument('--no-record', action='store_true')
    a = ap.parse_args()
    if a.side_axis.lstrip('+-') not in AXIS:
        sys.exit('--side-axis must be [+-]x, y or z')
    side_sign = -1.0 if a.side_axis.startswith('-') else 1.0
    with open(os.path.expanduser(a.target)) as fh:
        off = json.load(fh)
    if off.get('ref', 'left') != 'left':
        sys.exit('expects an offset of the RIGHT EE in the LEFT EE frame')
    Toff = T_rel(off)
    rng = np.random.default_rng(a.seed)

    rclpy.init()
    node = Hand()
    t0 = time.monotonic()
    while len(node.pose) < 2 and time.monotonic() - t0 < 5:
        rclpy.spin_once(node, timeout_sec=0.05)
    if len(node.pose) < 2:
        sys.exit('no /ik_solver/achieved_ee_pose_{l,r} -- is ffw_ik_solver_teleop running?')
    if not check_lift(node, a) and a.apply:
        node.destroy_node()
        rclpy.shutdown()
        sys.exit('lift check failed -- not starting episodes')
    spin_for(node, 0.3)                              # fresh EE poses after any lift move
    L0, R0 = node.T('l')[0], node.T('r')[0]
    L0[:3, 3] = np.array(a.left_centre) + [0.0, a.y_shift, 0.0]
    R0[:3, 3] = np.array(a.right_centre) + [0.0, a.y_shift, 0.0]
    print(f'centres: L0 {np.round(L0[:3, 3], 3)}  R0 {np.round(R0[:3, 3], 3)}')
    print(f'offset: R = L x [{1000 * np.array(off["rel_pos_m"]).round(4)} mm, Rz {off["yaw_deg"]:+.1f} deg]')
    mv = Mover(node, a)
    rec = None
    if a.apply and not a.no_record:
        from ee_episode_recorder import EpisodeRecorder
        rec = EpisodeRecorder(node, a.record_dir, a.record_hz, a.wrist_codec)
        spin_for(node, 3.0)
        print(f'recording to {rec.root} -- frames so far: {rec.status()}')

    def phase(p):
        node.phase = p

    def grip(side, closed):
        node.grip[side] = 1.0 if closed else 0.0
        print(f'  {ARM[side]} gripper {"CLOSE" if closed else "OPEN"}')

    def stay(goals, secs):
        Ts = {s: node.T(s)[0] if g is None else g for s, g in goals.items()}
        mv.run({s: ((lambda T=T: T), a.right_v, a.right_w) for s, T in Ts.items()}, hold=secs)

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
            print(f'\n=== episode {ep}')
            print('  start ' + describe('L', Ls, L0) + ' | ' + describe('R', Rs, R0))
            print('  mid   ' + describe('L', Lt, L0) + ' | R = live L x offset (exact)')
            if not a.apply:
                print('plan only -- add --apply to move')
                break
            if rec:
                d = rec.start(dict(episode=ep, L0=L0, R0=R0, Ls=Ls, Rs=Rs, Lt=Lt, offset=off,
                                   side_axis=a.side_axis, side_dist=a.side_dist,
                                   args=vars(a)))
                print(f'  recording {d}')
            node.hold(True, force=True)
            spin_for(node, 0.3)
            # 1. start
            phase('start')
            grip('r', True)
            grip('l', False)
            d = mv.run({'l': (lambda: Ls, a.right_v, a.right_w), 'r': (lambda: Rs, a.right_v, a.right_w)},
                       hold=a.grip_wait)
            print(f'  start reached ({d:.1f} s)')
            # 2. mid
            phase('mid')
            r_goal = lambda: node.T('l')[0] @ Toff  # noqa: E731
            d = mv.run({'l': (lambda: Lt, a.left_v, a.left_w), 'r': (r_goal, a.right_v, a.right_w)}, hold=0.5)
            rel = np.linalg.inv(node.T('l')[0]) @ node.T('r')[0]
            print(f'  mid ({d:.1f} s): R vs offset {1000 * np.linalg.norm(rel[:3, 3] - Toff[:3, 3]):.1f} mm, '
                  f'{math.degrees(rot_angle(rel[:3, :3] @ Toff[:3, :3].T)):.2f} deg')
            # 3. handover right -> left
            phase('handover')
            Rm = node.T('r')[0]
            grip('l', True)
            stay({'l': Lt, 'r': Rm}, a.grip_wait)
            grip('r', False)
            stay({'l': Lt, 'r': Rm}, a.grip_wait)
            # 4. right slides along its own axis
            phase('side')
            Rside = Rm.copy()
            Rside[:3, 3] = Rm[:3, 3] + side_sign * a.side_dist * Rm[:3, AXIS[a.side_axis[-1]]]
            d = mv.run({'l': (lambda: Lt, a.left_v, a.left_w), 'r': (lambda: Rside, a.right_v, a.right_w)},
                       hold=0.3)
            print(f'  right slid {1000 * a.side_dist:.0f} mm along its {a.side_axis} ({d:.1f} s)')
            # 5. operator
            phase('operator')
            node.release_grippers()
            for _ in range(3):
                node.hold(False)
                spin_for(node, 0.05)
            print('  YOUR TURN: SpaceMouse has both arms -- Enter: right closes, left opens, '
                  'both go back; q: quit')
            while True:
                rclpy.spin_once(node, timeout_sec=0.05)
                k = keys.get()
                if k in ('\n', '\r'):
                    break
                if k == 'q':
                    raise KeyboardInterrupt
            phase('regrasp')
            node.hold(True, force=True)
            spin_for(node, 0.3)
            grip('r', True)
            stay({'l': None, 'r': None}, a.grip_wait)
            grip('l', False)
            stay({'l': None, 'r': None}, a.grip_wait)
            # 6. back
            phase('back')
            d = mv.run({'l': (lambda: L0, a.left_v, a.left_w), 'r': (lambda: R0, a.right_v, a.right_w)},
                       hold=0.3)
            print(f'  back at the centres ({d:.1f} s)')
            if rec:
                d, meta = rec.stop(aborted=False)
                print(f'  saved {d}: {meta["rows"]} rows, '
                      + ', '.join(f'{n} {c["frames"]}' for n, c in meta['cameras'].items() if c['frames']))
            node.release_grippers()
            for _ in range(3):
                node.hold(False)
                spin_for(node, 0.05)
            phase('idle')
            print('  episode done, arms + grippers on the SpaceMouse -- Enter: next episode, q: quit')
            while True:
                rclpy.spin_once(node, timeout_sec=0.05)
                k = keys.get()
                if k in ('\n', '\r'):
                    break
                if k == 'q':
                    raise KeyboardInterrupt
    except (KeyboardInterrupt, EOFError):
        print('\nstopped')
    finally:
        keys.__exit__()
        if rec:
            r = rec.stop(aborted=True)
            if r:
                print(f'partial episode kept (meta aborted=true): {r[0]}')
            rec.close()
        node.release_grippers()
        for _ in range(3):
            node.hold(False)
            spin_for(node, 0.05)
        print('released both arms and grippers to the SpaceMouse')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
