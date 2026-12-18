#!/bin/bash
# ffw_spacemouse_controller: SpaceMouse teleop on the real robot (both arms + base/head/lift via joy_base).
#   ffw_spacemouse_controller [extra launch args...]      e.g.  ffw_spacemouse_controller unstick:=false
# Environment: ROS_DOMAIN_ID (default 30), FFW_RECORD=1 to also record the teleop topics to ~/ffw_bags/.
# Settings: lift locked, IK tolerance 0.1 mm, fine step 0.8, joint accel cap 15 rad/s^2, block_sideways,
# auto-unstick on (plan timing 1.15 rad/s, 2.65 rad/s^2, gripper 5.75 cm/s along the push).
# Normal control: no SMTM connector display. For the connector task use ffw_smtm_controller (same control + live
# detected parts and the measured right jaw in the viewer).
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-30}
source /opt/ros/jazzy/setup.bash
source ~/robotis_ws/install/setup.bash
if [ "${FFW_RECORD:-0}" = "1" ]; then
  mkdir -p ~/ffw_bags; B=~/ffw_bags/teleop_$(date +%Y%m%d_%H%M%S)
  ros2 bag record -o "$B" /left/joy /right/joy /joint_states /teleop_mode \
    /spacemouse/left/ee_target_pose /spacemouse/right/ee_target_pose /spacemouse/left/push /spacemouse/right/push \
    /ik_solver/achieved_ee_pose_l /ik_solver/achieved_ee_pose_r /ik_solver/unstick_status /ik_solver/unstick_event \
    /teleop_pose_changed /teleop_resync /leader/joint_trajectory_command_broadcaster_left/joint_trajectory \
    /leader/joint_trajectory_command_broadcaster_right/joint_trajectory /leader/joystick_controller_right/joint_trajectory \
    > /dev/null 2>&1 &
  BAG=$!; trap 'kill -INT $BAG 2>/dev/null' EXIT
  echo "[ffw_spacemouse_controller] recording to $B"
fi
echo "[${FFW_MODE_NAME:-ffw_spacemouse_controller}] ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
ros2 launch ffw_spacemouse spacemouse_unified_teleop.launch.py hardware_mode:=true lock_lift:=true \
  unstick:=true ik_tolerance:=0.0001 fine_step:=0.8 accel_limit:=15 block_sideways:=true \
  unstick_max_vel:=1.15 unstick_max_acc:=2.65 unstick_line_speed:=0.0575 "$@"
