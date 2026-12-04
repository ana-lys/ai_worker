#!/usr/bin/env python3
"""Scripted SpaceMouse wiggle for the dead-zone debug: replaces ONE SpaceMouse
with an exact, repeatable input and records the whole chain (record.sh).

How it avoids fighting the real SpaceMouse: that arm's joy_node is frozen
with SIGSTOP (no restart needed) and this script publishes on /<arm>/joy
instead, so the real mapper -> IK -> robot chain sees only the scripted
input. The driver is ALWAYS resumed (SIGCONT) on exit, Ctrl+C or error,
after a few zero messages.

Base safety: joy_base reads the right/left joy for the base/lift/head only in
BASE mode; in ARM mode it only watches buttons, and buttons are always 0
here. So: be in ARM mode (the default at startup).

Pattern on one EE axis: 2 s still, then for each level D (mm): `cycles`
square-wave cycles of +v for period/2, -v for period/2 (goal moves +D then
back -D), then 2 s still. v comes from the mapper's cubic map:
  goal speed = pos_step * publish_rate * (trans_sensitivity * a)^3

Usage: wiggle_override.py [--arm right] [--axis x] [--levels 0.5 1 2 3 5 8] [--no-record]
"""
import argparse
import os
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy

HERE = os.path.dirname(os.path.abspath(__file__))
AXIS_INDEX = {'x': 1, 'y': 0, 'z': 2}  # spacemouse_mapper.launch.py axis_x/y/z


def find_joy_node(arm):
    out = subprocess.run(['pgrep', '-f', f'joy_node .*__ns:=/{arm}( |$)'], capture_output=True, text=True).stdout
    pids = [int(p) for p in out.split()]
    if len(pids) != 1:
        sys.exit(f'expected exactly one /{arm} joy_node process, found {pids} -- is teleop running?')
    return pids[0]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--arm', default='right', choices=['right', 'left'])
    ap.add_argument('--axis', default='x', choices=['x', 'y', 'z'])
    ap.add_argument('--levels', type=float, nargs='+', default=[0.5, 1, 2, 3, 5, 8], help='goal travel per half-cycle, mm')
    ap.add_argument('--cycles', type=int, default=3)
    ap.add_argument('--period', type=float, default=2.0, help='s per back-and-forth')
    ap.add_argument('--pos-step', type=float, default=0.005)
    ap.add_argument('--rate', type=float, default=100.0, help='mapper publish_rate_hz')
    ap.add_argument('--sens', type=float, default=1.5, help='mapper trans_sensitivity')
    ap.add_argument('--no-record', action='store_true')
    a = ap.parse_args()
    if max(a.levels) > 15:
        sys.exit('levels above 15 mm refused -- this is a dead-zone test')

    half = a.period / 2
    plan = []
    for D in a.levels:
        v = D / 1000 / half                                  # m/s
        u = (v / (a.pos_step * a.rate)) ** (1 / 3) / a.sens  # axis value
        if u > 1.0 / a.sens:
            sys.exit(f'{D} mm needs axis {u:.2f} > max')
        plan.append((D, u))
    total = 4 + len(plan) * a.cycles * a.period

    pid = find_joy_node(a.arm)
    print(f'{a.arm.upper()} arm, EE {a.axis}: levels ' + ', '.join(f'{D:g} mm (axis {u:.3f})' for D, u in plan))
    print(f'Max goal travel {max(a.levels):g} mm from the start pose, {total:.0f} s total.')
    print(f'The {a.arm} SpaceMouse is OFF during the test (joy_node pid {pid} frozen). Hand on the E-stop.')
    if input('Robot in ARM mode, area clear? type yes: ').strip() != 'yes':
        sys.exit('cancelled')

    rclpy.init()
    node = Node('wiggle_override')
    pub = node.create_publisher(Joy, f'/{a.arm}/joy', 10)
    msg = Joy()
    msg.axes = [0.0] * 6
    msg.buttons = [0, 0]

    def send(u):
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.axes = [0.0] * 6
        msg.axes[AXIS_INDEX[a.axis]] = float(u)
        pub.publish(msg)

    rec = None
    if not a.no_record:
        rec = subprocess.Popen([os.path.join(HERE, 'record.sh'), f'wiggle_{a.arm}_{a.axis}'], start_new_session=True)
        time.sleep(2.0)  # let the recorder subscribe

    stopped = False
    def on_term(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_term)
    try:
        os.kill(pid, signal.SIGSTOP)
        stopped = True
        dt = 1.0 / a.rate
        t_next = time.monotonic()

        def hold(u, secs):
            nonlocal t_next
            end = time.monotonic() + secs
            while time.monotonic() < end:
                send(u)
                t_next += dt
                time.sleep(max(0.0, t_next - time.monotonic()))

        hold(0.0, 2.0)
        for D, u in plan:
            print(f'  level {D:g} mm', flush=True)
            for _ in range(a.cycles):
                hold(+u, half)
                hold(-u, half)
        hold(0.0, 2.0)
        print('done')
    except KeyboardInterrupt:
        print('\ninterrupted -- stopping input')
    finally:
        for _ in range(20):
            send(0.0)
            time.sleep(0.01)
        if stopped:
            os.kill(pid, signal.SIGCONT)
            print(f'{a.arm} SpaceMouse driver resumed')
        if rec:
            time.sleep(0.5)
            os.killpg(rec.pid, signal.SIGTERM)
            rec.wait(10)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
