#!/usr/bin/env bash
# Record one teleop session into ONE folder, everything on the same clock
# (CLOCK_REALTIME; robot follows this PC via chrony):
#
#   <out>/d405_*/ head_rgb/   stream_recorder.py --head : native JPEG / Z16,
#                             stamp_ns = camera capture time
#   <out>/audio/              audio_recorder.py : camera mic WAV + per-chunk stamp_ns
#   <out>/bag/                rosbag2 (mcap) of the topics below, NOT all topics:
#                             all-topic recording from the PC starves /joint_states
#                             over the robot link and joy_base suspends teleop.
#
# Usage:  record_session.sh [name]      stop with Ctrl+C (or q/Esc in the camera window)
# Needs:  unified receiver STOPPED (stream_recorder uses its UDP ports); teleop running.

OUT="$HOME/ffw_recordings/$(date +%Y%m%d_%H%M%S)${1:+_$1}"
HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"

TOPICS=(
  /joint_states
  # SpaceMouse EE goal (teleop_core path publishes /teleop_core/<arm>/ee_goal instead)
  /spacemouse/left/ee_target_pose   /spacemouse/right/ee_target_pose
  /spacemouse/left/ee_target_delta  /spacemouse/right/ee_target_delta
  /teleop_core/left/ee_goal         /teleop_core/right/ee_goal
  # what the IK solver aimed at / reached, and the joint commands it sent
  /ik_solver/target_ee_pose_l   /ik_solver/target_ee_pose_r
  /ik_solver/achieved_ee_pose_l /ik_solver/achieved_ee_pose_r
  /leader/joystick_controller_left/joint_trajectory
  /leader/joystick_controller_right/joint_trajectory
  # base / lift / mode
  /cmd_vel /teleop_mode
)

source /opt/ros/jazzy/setup.bash
source "$HOME/robotis_ws/install/setup.bash"

if pgrep -f '^/[^ ]*/realsense_udp_receiver' >/dev/null; then
  echo "The unified receiver is running -- stop it first (it holds the camera UDP ports):"
  echo "  pkill -INT -f '^/[^ ]*/realsense_udp_receiver'"
  exit 1
fi
if ! ros2 topic list 2>/dev/null | grep -qx /joint_states; then
  echo "WARNING: /joint_states not visible -- is the robot / teleop up? (continuing)"
fi

mkdir -p "$OUT"
echo "Recording to $OUT  (Ctrl+C or q/Esc in the camera window to stop)"

python3 -u "$HERE/stream_recorder.py" --out "$OUT" --head ${RECORD_NO_SHOW:+--no-show} &  PID_CAM=$!
python3 -u "$HERE/audio_recorder.py" --out "$OUT" > "$OUT/audio_recorder.log" 2>&1 &  PID_AUD=$!
ros2 bag record -s mcap -o "$OUT/bag" "${TOPICS[@]}" > "$OUT/bag_record.log" 2>&1 &  PID_BAG=$!

stop_all() {
  trap - INT TERM
  kill -INT $PID_CAM $PID_AUD 2>/dev/null
  kill -TERM $PID_BAG 2>/dev/null   # ros2 bag ignores SIGINT as a background job
  wait $PID_CAM $PID_AUD $PID_BAG 2>/dev/null
  echo
  echo "== $OUT"
  tail -2 "$OUT/audio_recorder.log"
  ros2 bag info "$OUT/bag" 2>/dev/null | grep -E 'Duration|Messages|Topic:' | sed 's/^/  /'
  exit 0
}
trap stop_all INT TERM
wait -n $PID_CAM $PID_AUD $PID_BAG   # any one ending (e.g. q in the window) stops the rest
stop_all
