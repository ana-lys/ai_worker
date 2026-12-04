#!/usr/bin/env bash
# Record every stage of the SpaceMouse -> IK -> robot chain for the
# "wiggle does nothing, then it suddenly moves" debug. Small topics only
# (never all-topic: that starves /joint_states over the robot link).
#
#   1 input     /left/joy /right/joy                    raw SpaceMouse axes
#   2 goal      /spacemouse/*/ee_target_pose|delta       mapper goal (+ /teleop_core/*/ee_goal)
#   3 target    /ik_solver/target_ee_pose_*              solver target after the 1 cm leash
#   4 IK        /ik_solver/achieved_ee_pose_*            IK solution
#   5 command   /leader/joystick_controller_*/joint_trajectory   joints sent to the robot
#   6 robot     /joint_states                            measured joints
#      + /ik_solver/real_ee_error_* /ik_solver/debug
#
# Usage: record.sh [name]   then wiggle, Ctrl+C to stop; analyze with analyze.py <dir>
OUT="$HOME/ffw_recordings/teleop_debug_$(date +%Y%m%d_%H%M%S)${1:+_$1}"
source /opt/ros/jazzy/setup.bash
source "$HOME/robotis_ws/install/setup.bash"
exec ros2 bag record -s mcap -o "$OUT" \
  /left/joy /right/joy \
  /spacemouse/left/ee_target_pose /spacemouse/right/ee_target_pose \
  /spacemouse/left/ee_target_delta /spacemouse/right/ee_target_delta \
  /teleop_core/left/ee_goal /teleop_core/right/ee_goal \
  /ik_solver/target_ee_pose_l /ik_solver/target_ee_pose_r \
  /ik_solver/achieved_ee_pose_l /ik_solver/achieved_ee_pose_r \
  /leader/joystick_controller_left/joint_trajectory /leader/joystick_controller_right/joint_trajectory \
  /joint_states \
  /ik_solver/real_ee_error_l /ik_solver/real_ee_error_r /ik_solver/debug
