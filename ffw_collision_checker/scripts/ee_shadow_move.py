#!/usr/bin/env python3
"""Reach a relative right-EE pose through a JOINT-SPACE plan from the shadow solver.

The primary IK is local: from a far start its straight EE path can pin the
right shoulder roll (arm_r_joint2) at its 0 limit and stall short of the goal.
This asks /ik_shadow/solve_ee_pose (ffw_ik_shadow_solver: no-finger model,
lowest collision margin, restarts from perturbed postures) for a whole-arm
joint solution, then executes it:

  1. joy_hand held (/spacemouse/{left,right}/external_hold), primary switched
     to goal_source 'rail' (/teleop_goal_source)
  2. linear joint interpolation current -> solution streamed on /qpos_rail at
     50 Hz, no joint faster than --joint-vmax (the primary snaps + clears to
     its collision margin every tick)
  3. goal_source back to 'ee', a short EE alignment on /quest/right/ee_target_pose
     to the exact target, release

Target: the right EE relative to the LEFT EE's live pose -- --target JSON
(ee_goal_override.py --save) or --rel X Y Z [--yaw-deg D] (default 0 0 0, 90).

    python3 ee_shadow_move.py --target ~/ee_offset.json            # plan only
    python3 ee_shadow_move.py --rel 0 0 0 --yaw-deg 90 --apply
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ee_goal_override import Override, R_to_q, Rz, rot_angle, slerp, spin_for  # noqa: E402

try:
    from ffw_collision_checker.srv import SolveEePose
except ImportError:
    sys.exit('ffw_collision_checker interfaces not found -- source ~/robotis_ws/install/setup.bash')


def to_pose(T):
    p = Pose()
    p.position.x, p.position.y, p.position.z = map(float, T[:3, 3])
    q = R_to_q(T[:3, :3])
    p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z = map(float, q)
    return p


class Shadow(Override):
    def __init__(self):
        super().__init__()
        self.js = {}
        self.create_subscription(JointState, '/joint_states',
                                 lambda m: self.js.update(dict(zip(m.name, m.position))), 20)
        self.cli = self.create_client(SolveEePose, '/ik_shadow/solve_ee_pose')
        self.rail_pub = self.create_publisher(JointState, '/qpos_rail', 10)
        self.src_pub = self.create_publisher(String, '/teleop_goal_source', 10)

    def goal_source(self, gs):
        for _ in range(3):
            self.src_pub.publish(String(data=gs))
            spin_for(self, 0.05)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--target', help='relative offset JSON (ee_goal_override.py --save)')
    ap.add_argument('--rel', type=float, nargs=3, default=[0.0, 0.0, 0.0], metavar=('X', 'Y', 'Z'),
                    help='right EE position in the left EE local frame [m] (default 0 0 0)')
    ap.add_argument('--yaw-deg', type=float, default=90.0, help='exact rotation about left local z')
    ap.add_argument('--apply', action='store_true', help='execute (default: plan only)')
    ap.add_argument('--joint-vmax', type=float, default=0.3, help='max joint speed [rad/s]')
    ap.add_argument('--max-iterations', type=int, default=0, help='shadow solve iterations (0 = node default)')
    ap.add_argument('--accept-mm', type=float, default=5.0, help='refuse a plan further than this [mm]')
    a = ap.parse_args()
    if a.target:
        with open(os.path.expanduser(a.target)) as fh:
            off = json.load(fh)
        if off.get('ref', 'left') != 'left':
            sys.exit('expects an offset of the RIGHT EE in the LEFT EE frame')
        a.rel, a.yaw_deg = off['rel_pos_m'], off['yaw_deg']

    rclpy.init()
    node = Shadow()
    t0 = time.monotonic()
    while (len(node.pose) < 2 or not node.js) and time.monotonic() - t0 < 5:
        rclpy.spin_once(node, timeout_sec=0.05)
    if len(node.pose) < 2:
        sys.exit('no /ik_solver/achieved_ee_pose_{l,r} -- is ffw_ik_solver_teleop running?')
    if not node.cli.wait_for_service(timeout_sec=3.0):
        sys.exit('no /ik_shadow/solve_ee_pose -- start: ros2 run ffw_collision_checker ffw_ik_shadow_solver')

    L, _ = node.T('l')
    G = np.eye(4)
    G[:3, :3] = L[:3, :3] @ Rz(math.radians(a.yaw_deg))
    G[:3, 3] = L[:3, :3] @ np.array(a.rel) + L[:3, 3]
    req = SolveEePose.Request()
    req.solve_right = True
    req.right_target = to_pose(G)
    req.skip_goal_constraints = True
    req.max_iterations = a.max_iterations
    fut = node.cli.call_async(req)
    t0 = time.monotonic()
    while not fut.done() and time.monotonic() - t0 < 30:
        rclpy.spin_once(node, timeout_sec=0.05)
    if not fut.done():
        sys.exit('shadow solve timed out')
    res = fut.result()
    dist_mm, rot_deg = 1000 * res.right_dist_to_goal, math.degrees(res.right_rot_to_goal)
    seed = getattr(res, 'seed_attempt', 0)
    print(f'shadow: {res.message}')
    print(f'  right EE would be {dist_mm:.1f} mm / {rot_deg:.2f} deg from the target '
          f'(seed {"live" if seed == 0 else seed}, {res.iterations} it, min collision dist '
          f'{1000 * res.min_collision_dist:.1f} mm)')
    sol = dict(zip(res.solution.name, res.solution.position))
    deltas = sorted(((abs(sol[n] - node.js.get(n, sol[n])), n) for n in sol), reverse=True)
    print('  largest joint changes: ' + ', '.join(f'{n} {math.degrees(d):+.1f} deg' for d, n in deltas[:5]))
    if dist_mm > a.accept_mm:
        print(f'refusing: the best plan is {dist_mm:.1f} mm off (> --accept-mm {a.accept_mm})')
        rclpy.shutdown()
        return
    if not a.apply:
        print('plan only -- add --apply to execute')
        rclpy.shutdown()
        return

    names = list(res.solution.name)
    q0 = np.array([node.js.get(n, sol[n]) for n in names])
    q1 = np.array([sol[n] for n in names])
    dur = max(1.0, float(np.max(np.abs(q1 - q0))) / a.joint_vmax)
    print(f'executing joint plan over {dur:.1f} s (rail), then EE alignment')
    node.hold(True, force=True)
    spin_for(node, 0.3)
    try:
        node.goal_source('rail')
        t0 = time.monotonic()
        while True:
            u = min(1.0, (time.monotonic() - t0) / dur)
            s = u * u * (3 - 2 * u)
            m = JointState()
            m.header.stamp = node.get_clock().now().to_msg()
            m.name = names
            m.position = [float(v) for v in q0 + s * (q1 - q0)]
            node.rail_pub.publish(m)
            node.hold(True)
            spin_for(node, 0.02)
            if u >= 1.0 and time.monotonic() - t0 > dur + 1.0:
                break
        node.goal_source('ee')
        spin_for(node, 0.3)
        # exact finish on the EE path (small correction, live left pose)
        R0, _ = node.T('r')
        q_a, t0 = R_to_q(R0[:3, :3]), time.monotonic()
        while time.monotonic() - t0 < 3.0:
            L, _ = node.T('l')
            G[:3, :3] = L[:3, :3] @ Rz(math.radians(a.yaw_deg))
            G[:3, 3] = L[:3, :3] @ np.array(a.rel) + L[:3, 3]
            k = min(1.0, (time.monotonic() - t0) / 1.0)
            node.send('r', R0[:3, 3] + k * (G[:3, 3] - R0[:3, 3]), slerp(q_a, R_to_q(G[:3, :3]), k))
            node.hold(True)
            spin_for(node, 1 / 30)
    except KeyboardInterrupt:
        print('stopped')
    finally:
        node.goal_source('ee')
        for _ in range(3):
            node.hold(False)
            spin_for(node, 0.05)
        print('goal_source ee, both arms released to the SpaceMouse')
    spin_for(node, 0.3)
    L, _ = node.T('l')
    R, _ = node.T('r')
    G[:3, :3] = L[:3, :3] @ Rz(math.radians(a.yaw_deg))
    G[:3, 3] = L[:3, :3] @ np.array(a.rel) + L[:3, 3]
    print(f'final error: {1000 * np.linalg.norm(R[:3, 3] - G[:3, 3]):.1f} mm, '
          f'{math.degrees(rot_angle(G[:3, :3] @ R[:3, :3].T)):.2f} deg')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
