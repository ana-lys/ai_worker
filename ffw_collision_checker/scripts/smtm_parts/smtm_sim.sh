#!/bin/bash
# SMTM controller in SIMULATION: the real teleop stack (SpaceMice, joy_hand, ffw_ik_solver_teleop) on a fake robot,
# with a simulated connector rack instead of the detector (smtm_sim:=true):
#   6 females in a row in front of the robot + the male connector clamped in the right gripper (the male follows
#   the gripper every tick, so moving the arm aims the orange rods / red balls / green line as on the real robot).
# Viewer: keys 1-6 select a female, 0 = free camera; over a bottom half: left drag = orbit, right drag = pan,
#   wheel = zoom, shift+wheel = fov; Backspace = reset views; "Save views" button / S = save the two bottom-view
#   cameras as JSON (~/.config/ffw/smtm_split_cams.json, loaded again at the next start).
# ISOLATED: own ROS domain + localhost-only discovery, so nothing reaches the real robot.
#   smtm_sim.sh [start_pose 1..9] [extra launch args...]        e.g. smtm_sim.sh 8 collision_scale:=0.4
#   teleport the fake robot:  SIM_DOMAIN=78 teleport.sh N
export ROS_DOMAIN_ID=${SIM_DOMAIN:-78} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/jazzy/setup.bash; source ~/robotis_ws/install/setup.bash
HERE=$(cd "$(dirname "$0")" && pwd)
START=${1:-8}; shift
python3 "$HERE/../unstick/fake_robot.py" "$HERE/../unstick/poses" "$START" < /dev/null &
FAKE=$!; trap "kill $FAKE 2>/dev/null" EXIT
sleep 1
ros2 launch ffw_spacemouse spacemouse_unified_teleop.launch.py hardware_mode:=true \
  lock_lift:=true unstick:=true ik_tolerance:=0.0001 fine_step:=0.8 accel_limit:=15 block_sideways:=true \
  unstick_max_vel:=1.15 unstick_max_acc:=2.65 unstick_line_speed:=0.0575 smtm_sim:=true \
  wait_for_stable_joint_states:=false "$@"
