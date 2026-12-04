#!/usr/bin/env python3
"""Fake robot for trying the teleop stack without hardware (run it ISOLATED, see sim_unstick.sh):
publishes /joint_states at 100 Hz, follows the solver's arm / lift / gripper commands instantly, and teleports.
  fake_robot.py pose_dir [start_index]
  teleport: type a pose number + Enter in this terminal, or  ros2 topic pub --once /fake_robot/teleport std_msgs/String "data: '3'"
A teleport snaps the joints and sends /teleop_resync, so the solver and both mappers re-sync to the new pose."""
import sys, os, glob, threading, rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory
from std_msgs.msg import String, Empty

poses = sorted(glob.glob(os.path.join(sys.argv[1], "*.txt")), key=lambda p: int(os.path.basename(p).split("_")[0]))
load = lambda p: {l.split()[0]: float(l.split()[1]) for l in open(p) if l.strip()}
rclpy.init(); n = Node("fake_robot"); lock = threading.Lock()
q = load(poses[int(sys.argv[2]) - 1 if len(sys.argv) > 2 else 0])
js = n.create_publisher(JointState, "/joint_states", 10); rs = n.create_publisher(Empty, "/teleop_resync", 10)

def follow(m):
    if not m.points: return
    with lock:
        for name, v in zip(m.joint_names, m.points[-1].positions):
            if name in q: q[name] = v
for t in ("/leader/joint_trajectory_command_broadcaster_left/joint_trajectory",
          "/leader/joint_trajectory_command_broadcaster_right/joint_trajectory",
          "/leader/joystick_controller_right/joint_trajectory"):
    n.create_subscription(JointTrajectory, t, follow, 10)

def teleport(k):
    try: p = poses[int(k) - 1]
    except (ValueError, IndexError): print(f"no pose {k!r}"); return
    with lock: q.clear(); q.update(load(p))
    rs.publish(Empty()); print(f"teleported to {os.path.basename(p)}", flush=True)
n.create_subscription(String, "/fake_robot/teleport", lambda m: teleport(m.data), 10)


def pub():
    m = JointState(); m.header.stamp = n.get_clock().now().to_msg()
    with lock: m.name, m.position = list(q), list(q.values())
    js.publish(m)
n.create_timer(0.01, pub)
if not sys.stdin.isatty():                   # started in the background: no keyboard, teleport via the topic only
    print("teleport with teleport.sh N", flush=True); rclpy.spin(n); sys.exit(0)
threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
print("poses:\n" + "\n".join(f"  {i+1}: {os.path.basename(p)}" for i, p in enumerate(poses)) + "\ntype a number + Enter to teleport", flush=True)
for line in sys.stdin: teleport(line.strip())
