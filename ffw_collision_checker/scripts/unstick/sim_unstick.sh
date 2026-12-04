#!/bin/bash
# Try the real teleop stack (SpaceMice, joy_hand, ffw_ik_solver_teleop, auto-unstick) on a fake robot.
# ISOLATED: own ROS domain + localhost-only discovery, so nothing reaches the real robot.
#   sim_unstick.sh [start_pose 1..9] [extra launch args...]      teleport:  teleport.sh N
export ROS_DOMAIN_ID=${SIM_DOMAIN:-77} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/jazzy/setup.bash; source ~/robotis_ws/install/setup.bash
HERE=$(cd "$(dirname "$0")" && pwd); START=${1:-1}; shift
python3 "$HERE/fake_robot.py" "$HERE/poses" "$START" < /dev/null &
FAKE=$!; trap "kill $FAKE 2>/dev/null" EXIT
sleep 1
ros2 launch ffw_spacemouse spacemouse_unified_teleop.launch.py hardware_mode:=true \
  unstick:=true ik_tolerance:=0.0001 fine_step:=0.8 accel_limit:=15 block_sideways:=true "$@"
