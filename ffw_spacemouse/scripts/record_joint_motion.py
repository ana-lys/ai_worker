#!/usr/bin/env python3
"""Record /joint_states from the moment the robot starts moving until it has
been still for --still-sec seconds (default 5), then save a CSV and exit.

Read-only: only subscribes to /joint_states, never commands the robot.

Motion detection: a joint counts as "moved" when its position drifts more than
--thresh rad (default 0.002) from the last anchor pose. Each move resets the
anchor and the stillness timer. Comparing against an anchor, not the previous
sample, keeps encoder noise from looking like motion.

Usage:
  python3 record_joint_motion.py                      # -> joint_motion_<stamp>.csv
  python3 record_joint_motion.py -o run1.csv --still-sec 5 --thresh 0.002
  python3 record_joint_motion.py --joints arm_l_joint1 arm_l_joint2 ...
  python3 record_joint_motion.py --keep-tail          # keep the final still period
"""
import argparse
import csv
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


class JointMotionRecorder(Node):
    def __init__(self, args):
        super().__init__('joint_motion_recorder')
        self.args = args
        self.names = None          # ordered joint list fixed on first message
        self.anchor = None         # last position counted as "moving"
        self.recording = False
        self.done = False
        self.t0 = None
        self.last_move_wall = None
        self.last_move_idx = 0
        self.rows = []             # (t_rel, wall_time, positions..., velocities...)
        self.create_subscription(JointState, args.topic, self.cb, qos_profile_sensor_data)
        self.create_timer(0.1, self.check_stop)
        self.create_timer(2.0, self.heartbeat)
        self.msg_count = 0
        self.get_logger().info(
            f'Waiting for motion on {args.topic} (thresh {args.thresh} rad, '
            f'stop after {args.still_sec} s still)...')

    def cb(self, msg: JointState):
        if self.done:
            return
        self.msg_count += 1
        pos_map = dict(zip(msg.name, msg.position))
        vel_map = dict(zip(msg.name, msg.velocity)) if msg.velocity else {}
        if self.names is None:
            wanted = self.args.joints or list(msg.name)
            missing = [j for j in wanted if j not in pos_map]
            if missing:
                self.get_logger().warn(f'Joints not in /joint_states (ignored): {missing}')
            self.names = [j for j in wanted if j in pos_map]
            self.get_logger().info(f'Tracking {len(self.names)} joints')
        if any(j not in pos_map for j in self.names):
            return  # partial message (e.g. other publisher); skip
        q = [pos_map[j] for j in self.names]
        dq = [vel_map.get(j, float('nan')) for j in self.names]
        now = time.time()

        if self.anchor is None:
            self.anchor = q
            return

        moved = [j for j, a, b in zip(self.names, self.anchor, q) if abs(b - a) > self.args.thresh]
        if moved:
            self.anchor = q
            if not self.recording:
                self.recording = True
                self.t0 = now
                self.get_logger().info(f'Motion detected ({", ".join(moved[:4])}...) -> recording')
            self.last_move_wall = now

        if self.recording:
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.rows.append([now - self.t0, stamp] + q + dq)
            if moved:
                self.last_move_idx = len(self.rows)

    def heartbeat(self):
        if self.done:
            return
        if self.msg_count == 0:
            self.get_logger().warn(f'No messages on {self.args.topic} yet '
                                   '(is joint_state_broadcaster active?)')
        elif self.recording:
            still = time.time() - self.last_move_wall
            self.get_logger().info(f'recording: {len(self.rows)} samples, still for {still:.1f} s')

    def check_stop(self):
        if self.done or not self.recording:
            return
        if time.time() - self.last_move_wall >= self.args.still_sec:
            self.save()
            self.done = True

    def save(self):
        rows = self.rows if self.args.keep_tail else self.rows[:self.last_move_idx]
        header = (['t', 'stamp'] + [f'{j}_pos' for j in self.names]
                  + [f'{j}_vel' for j in self.names])
        with open(self.args.output, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(header)
            w.writerows(rows)
        dur = rows[-1][0] if rows else 0.0
        self.get_logger().info(
            f'Robot still for {self.args.still_sec} s -> saved {len(rows)} samples '
            f'({dur:.2f} s of motion) to {self.args.output}')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('-o', '--output',
                   default=f'joint_motion_{datetime.now():%Y%m%d_%H%M%S}.csv')
    p.add_argument('--topic', default='/joint_states')
    p.add_argument('--still-sec', type=float, default=5.0)
    p.add_argument('--thresh', type=float, default=0.002, help='rad of drift that counts as motion')
    p.add_argument('--joints', nargs='+', help='subset of joints (default: all)')
    p.add_argument('--keep-tail', action='store_true', help='keep the final still period in the file')
    args = p.parse_args()

    rclpy.init()
    node = JointMotionRecorder(args)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        if node.recording and not node.done:
            node.get_logger().info('Interrupted -> saving what was recorded')
            node.save()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
