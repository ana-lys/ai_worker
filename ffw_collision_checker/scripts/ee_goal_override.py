#!/usr/bin/env python3
"""Override one EE goal so the two EEs have an EXACT relative orientation:
the moving arm's rotation = reference arm's rotation x Rz(yaw) about the
reference's LOCAL z (yaw = nearest multiple of 90 deg, or --yaw-deg), which
also zeroes any residual relative roll/pitch. Position is kept unless given.

Reads   /ik_solver/achieved_ee_pose_{l,r}   (solver MuJoCo world frame "map")
Writes  /quest/{left,right}/ee_target_pose  (the solver's absolute-goal input;
        leashed per message, so the target is streamed along a smooth path)

Default is read-only: prints the current relative pose. --apply moves.

    ros2 run ffw_collision_checker ee_goal_override.py                  # report
    ros2 run ffw_collision_checker ee_goal_override.py --apply          # snap to nearest 90
    ros2 run ffw_collision_checker ee_goal_override.py --apply --yaw-deg -90
    ros2 run ffw_collision_checker ee_goal_override.py --apply --rel 0 0 0.10   # 10 cm along ref local z
    ros2 run ffw_collision_checker ee_goal_override.py --ref right --apply      # move the LEFT arm
    ros2 run ffw_collision_checker ee_goal_override.py --goto left 0.50 0.05 0.75 --apply
                                     # move ONE EE to an absolute position, own rotation kept
    ros2 run ffw_collision_checker ee_goal_override.py --save ~/ee_offset.json  # record current offset
    ros2 run ffw_collision_checker ee_goal_override.py --target ~/ee_offset.json --apply  # restore it

While moving, both arms are put on /spacemouse/{left,right}/external_hold
(re-sent every 0.2 s, as peg_hole_stroke.py does): joy_hand goes silent, so
its 100 Hz delta stream cannot pull the goal back, and the left arm stays put.
Release (also on Ctrl-C) re-bases joy_hand onto the achieved pose -- no jump.
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import Bool


def q_to_R(w, x, y, z):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def R_to_q(R):
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return np.array([0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s])
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2
    q = np.zeros(4)
    q[0] = (R[k, j] - R[j, k]) / s
    q[1 + i] = 0.25 * s
    q[1 + j] = (R[j, i] + R[i, j]) / s
    q[1 + k] = (R[k, i] + R[i, k]) / s
    return q


def Rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def rot_angle(R):
    return math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2)))


def rpy_deg(R):  # R = Rz(yaw) Ry(pitch) Rx(roll)
    return (math.degrees(math.atan2(R[2, 1], R[2, 2])), math.degrees(-math.asin(max(-1, min(1, R[2, 0])))),
            math.degrees(math.atan2(R[1, 0], R[0, 0])))


def slerp(q0, q1, u):
    d = float(np.dot(q0, q1))
    if d < 0:
        q1, d = -q1, -d
    if d > 0.9995:
        q = q0 + u * (q1 - q0)
        return q / np.linalg.norm(q)
    th = math.acos(d)
    return (math.sin((1 - u) * th) * q0 + math.sin(u * th) * q1) / math.sin(th)


class Override(Node):
    def __init__(self):
        super().__init__('ee_goal_override')
        self.pose = {}
        for side in ('l', 'r'):
            self.create_subscription(PoseStamped, f'/ik_solver/achieved_ee_pose_{side}',
                                     lambda m, s=side: self.pose.__setitem__(s, (time.monotonic(), m)), 10)
        self.pub = {s: self.create_publisher(PoseStamped, f'/quest/{n}/ee_target_pose', 10)
                    for s, n in (('l', 'left'), ('r', 'right'))}
        self.hold_pubs = [self.create_publisher(Bool, f'/spacemouse/{n}/external_hold', 10)
                          for n in ('left', 'right')]
        self.last_hold = 0.0

    def hold(self, on, force=False):
        now = time.monotonic()
        if force or not on or now - self.last_hold >= 0.2:
            for p in self.hold_pubs:
                p.publish(Bool(data=on))
            self.last_hold = now

    def T(self, side):
        t, m = self.pose[side]
        p, q = m.pose.position, m.pose.orientation
        T = np.eye(4)
        T[:3, :3] = q_to_R(q.w, q.x, q.y, q.z)
        T[:3, 3] = [p.x, p.y, p.z]
        return T, time.monotonic() - t

    def send(self, side, p, q):
        m = PoseStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'map'
        m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, p)
        m.pose.orientation.w, m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z = map(float, q)
        self.pub[side].publish(m)


def spin_for(node, secs):
    t0 = time.monotonic()
    while time.monotonic() - t0 < secs:
        rclpy.spin_once(node, timeout_sec=0.01)


def report(node, ref, mov, label):
    Tr, _ = node.T(ref)
    Tm, _ = node.T(mov)
    rel = np.linalg.inv(Tr) @ Tm
    roll, pitch, yaw = rpy_deg(rel[:3, :3])
    print(f'{label}: {mov.upper()} in {ref.upper()} local frame: pos ({rel[0, 3]:+.4f}, {rel[1, 3]:+.4f}, '
          f'{rel[2, 3]:+.4f}) m  |d| {np.linalg.norm(rel[:3, 3]):.4f} m  rpy ({roll:+.2f}, {pitch:+.2f}, '
          f'{yaw:+.2f}) deg')
    return rel


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--ref', choices=('left', 'right'), default='left', help='arm that stays (frame reference)')
    ap.add_argument('--apply', action='store_true', help='actually stream the new goal (default: report only)')
    ap.add_argument('--yaw-deg', type=float, default=None,
                    help='exact rotation about the ref local z (default: nearest multiple of 90)')
    g = ap.add_mutually_exclusive_group()
    g.add_argument('--rel', type=float, nargs=3, metavar=('X', 'Y', 'Z'),
                   help='moving EE position in the ref EE local frame [m] (default: keep)')
    g.add_argument('--abs', type=float, nargs=3, metavar=('X', 'Y', 'Z'),
                   help='moving EE position in the solver world frame [m] (default: keep)')
    g.add_argument('--goto', nargs=4, metavar=('ARM', 'X', 'Y', 'Z'),
                   help='move ARM (left/right) to world position X Y Z [m], keeping its own '
                        'orientation (the other arm stays put)')
    g.add_argument('--target', metavar='JSON',
                   help='use a --save file: its ref/moving arm, local offset and exact yaw')
    ap.add_argument('--save', metavar='JSON',
                    help='record the CURRENT local offset of the moving EE plus the snapped yaw '
                         '(or --yaw-deg) as the target -- roll/pitch are saved as exactly 0')
    ap.add_argument('--vmax', type=float, default=0.01, help='path speed [m/s]')
    ap.add_argument('--wmax-deg', type=float, default=5.0, help='path angular speed [deg/s]')
    ap.add_argument('--hold', type=float, default=2.0, help='keep publishing the final goal this long [s]')
    a = ap.parse_args()
    saved = None
    if a.target:
        with open(os.path.expanduser(a.target)) as fh:
            saved = json.load(fh)
        a.ref = saved['ref']
        a.rel = saved['rel_pos_m']
        if a.yaw_deg is None:
            a.yaw_deg = saved['yaw_deg']
    if a.goto:
        if a.goto[0] not in ('left', 'right'):
            sys.exit('--goto ARM must be left or right')
        a.ref = 'right' if a.goto[0] == 'left' else 'left'
    ref = a.ref[0]
    mov = 'r' if ref == 'l' else 'l'

    rclpy.init()
    node = Override()
    t0 = time.monotonic()
    while len(node.pose) < 2 and time.monotonic() - t0 < 5:
        rclpy.spin_once(node, timeout_sec=0.05)
    if len(node.pose) < 2:
        sys.exit('no /ik_solver/achieved_ee_pose_{l,r} -- is ffw_ik_solver_teleop running?')
    rel = report(node, ref, mov, 'now ')
    cur_yaw = math.degrees(math.atan2(rel[1, 0], rel[0, 0]))
    yaw = a.yaw_deg if a.yaw_deg is not None else 90.0 * round(cur_yaw / 90.0)
    if a.save:
        rec = dict(ref=a.ref, moving={'l': 'left', 'r': 'right'}[mov],
                   rel_pos_m=[float(v) for v in rel[:3, 3]], yaw_deg=float(yaw),
                   measured_rpy_deg=[round(v, 3) for v in rpy_deg(rel[:3, :3])],
                   time=time.strftime('%Y-%m-%d %H:%M:%S'),
                   note='moving EE pose in the ref EE local frame; target rotation = '
                        'Rz(yaw_deg) exactly (roll = pitch = 0)')
        path = os.path.expanduser(a.save)
        with open(path, 'w') as fh:
            json.dump(rec, fh, indent=2)
        print(f'saved {path}: offset ({rec["rel_pos_m"][0]:+.4f}, {rec["rel_pos_m"][1]:+.4f}, '
              f'{rec["rel_pos_m"][2]:+.4f}) m in {a.ref.upper()} local frame, yaw {yaw:+.1f} deg exact')
    Tr, _ = node.T(ref)
    Tm, _ = node.T(mov)
    R_goal = Tr[:3, :3] @ Rz(math.radians(yaw))
    if a.goto:
        R_goal = Tm[:3, :3].copy()                    # own orientation kept
        p_goal = np.array([float(v) for v in a.goto[1:]])
        print(f'goto: {a.goto[0]} EE from {np.round(Tm[:3, 3], 3)} to {np.round(p_goal, 3)} m '
              f'(orientation kept)')
    elif a.rel is not None:
        p_goal = Tr[:3, :3] @ np.array(a.rel) + Tr[:3, 3]
    elif a.abs is not None:
        p_goal = np.array(a.abs)
    else:
        p_goal = Tm[:3, 3].copy()
    d_pos = np.linalg.norm(p_goal - Tm[:3, 3])
    d_rot = math.degrees(rot_angle(R_goal @ Tm[:3, :3].T))
    if a.goto:
        print(f'move {d_pos * 1000:.1f} mm, rotate {d_rot:.2f} deg')
    else:
      print(f'goal: {mov.upper()} = {ref.upper()} x Rz({yaw:+.1f} deg) about {ref.upper()} local z, '
          f'pos {"kept" if a.rel is None and a.abs is None else "set"}; move {d_pos * 1000:.1f} mm, '
          f'rotate {d_rot:.2f} deg' + (f'  [target {a.target}]' if a.target else ''))
    if not a.apply:
        print('report only -- add --apply to move')
        node.destroy_node()
        rclpy.shutdown()
        return

    T_dur = max(d_pos / a.vmax, d_rot / a.wmax_deg, 0.5)
    q0, q1 = R_to_q(Tm[:3, :3]), R_to_q(R_goal)
    p0 = Tm[:3, 3].copy()
    print(f'streaming over {T_dur:.1f} s + {a.hold:.1f} s hold (Ctrl-C stops; the arm holds its last goal)')
    node.hold(True, force=True)
    spin_for(node, 0.3)                                   # let joy_hand go silent first
    try:
        t_start = time.monotonic()
        while True:
            u = min(1.0, (time.monotonic() - t_start) / T_dur)
            s = u * u * (3 - 2 * u)                       # smoothstep: zero speed at both ends
            if not a.goto and (a.rel is not None or a.abs is None):
                # goal follows the reference EE's live pose (it should stay put;
                # if it settles slightly the offset is still exact)
                Tr_now, age = node.T(ref)
                if age < 0.5:
                    R_goal = Tr_now[:3, :3] @ Rz(math.radians(yaw))
                    q1 = R_to_q(R_goal)
                    if a.rel is not None:
                        p_goal = Tr_now[:3, :3] @ np.array(a.rel) + Tr_now[:3, 3]
            node.send(mov, p0 + s * (p_goal - p0), slerp(q0, q1, s))
            node.hold(True)
            spin_for(node, 1 / 30)
            if time.monotonic() - t_start > T_dur + a.hold:
                break
    except KeyboardInterrupt:
        print('stopped')
    finally:
        for _ in range(3):
            node.hold(False)
            spin_for(node, 0.05)
        print('released both arms to the SpaceMouse (external_hold off)')
    spin_for(node, 0.3)
    rel = report(node, ref, mov, 'done')
    Tm, _ = node.T(mov)
    print(f'final error vs goal: {np.linalg.norm(Tm[:3, 3] - p_goal) * 1000:.1f} mm, '
          f'{math.degrees(rot_angle(R_goal @ Tm[:3, :3].T)):.2f} deg')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
