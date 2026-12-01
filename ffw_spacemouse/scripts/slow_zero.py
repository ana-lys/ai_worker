#!/usr/bin/env python3
"""Slowly drive the SG2 arm and head joints to zero.

Reads the current pose from /joint_states once, then streams
JointTrajectory points on the same topics the IK teleop solver uses
(ffw_ik_solver_teleop.cpp), interpolating start -> 0 over --duration
seconds with a smoothstep profile. Wheels/steer, lift and grippers are
not commanded.

Do NOT run while the IK solver / teleop is up: it publishes on the same
topics and the two will fight.

    python3 slow_zero.py                  # 10 s, everything
    python3 slow_zero.py --duration 15
    python3 slow_zero.py --exclude head_joint1,head_joint2
"""
import argparse
import sys

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


def arm(p):
    return [f'arm_{p}_joint{i}' for i in range(1, 8)]


GROUPS = {
    '/leader/joint_trajectory_command_broadcaster_left/joint_trajectory': arm('l'),
    '/leader/joint_trajectory_command_broadcaster_right/joint_trajectory': arm('r'),
    '/leader/joystick_controller_left/joint_trajectory': ['head_joint1', 'head_joint2'],
}


class SlowZero(Node):
    def __init__(self, duration, rate, exclude):
        super().__init__('slow_zero')
        self.duration = duration
        self.exclude = exclude
        self.start = None      # {joint: position} captured from first joint_states
        self.t0 = None
        self.done = False
        self.pubs = {t: self.create_publisher(JointTrajectory, t, 10) for t in GROUPS}
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info('waiting for /joint_states ...')

    def on_js(self, msg):
        if self.start is not None:
            return
        pos = dict(zip(msg.name, msg.position))
        wanted = [j for js in GROUPS.values() for j in js if j not in self.exclude]
        missing = [j for j in wanted if j not in pos]
        if missing:
            self.get_logger().warn(f'joint_states missing {missing}, waiting', throttle_duration_sec=2.0)
            return
        self.start = {j: pos[j] for j in wanted}
        self.t0 = self.get_clock().now()
        worst = max(self.start.items(), key=lambda kv: abs(kv[1]))
        self.get_logger().info(
            f'start captured; largest move {worst[0]} {worst[1]:+.3f} -> 0 '
            f'over {self.duration:.1f} s')

    def tick(self):
        if self.start is None or self.done:
            return
        t = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
        s = min(t / self.duration, 1.0)
        a = s * s * (3.0 - 2.0 * s)  # smoothstep: zero velocity at both ends
        for topic, joints in GROUPS.items():
            joints = [j for j in joints if j in self.start]
            if not joints:
                continue
            traj = JointTrajectory()
            traj.joint_names = joints
            pt = JointTrajectoryPoint()
            pt.positions = [(1.0 - a) * self.start[j] for j in joints]
            pt.velocities = [0.0] * len(joints)
            # time_from_start = 0, same as the IK solver stream
            traj.points = [pt]
            self.pubs[topic].publish(traj)
        if s >= 1.0:
            self.get_logger().info('reached zero')
            self.done = True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--duration', type=float, default=10.0, help='seconds to reach zero')
    ap.add_argument('--rate', type=float, default=50.0, help='publish rate [Hz]')
    ap.add_argument('--exclude', default='', help='comma-separated joints to leave alone')
    args, ros_args = ap.parse_known_args()
    exclude = {j.strip() for j in args.exclude.split(',') if j.strip()}

    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = SlowZero(args.duration, args.rate, exclude)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
