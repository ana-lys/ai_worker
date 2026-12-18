#!/bin/bash
# ffw_smtm_controller: SMTM connector control = ffw_spacemouse_controller (same settings, same args) plus, in the
# viewer, the live detected connector parts (male, female F1..F6 + latches; viewer keys 1-6 = split view on that female, 0 = free camera) and the right top jaw at the detector's
# measured angle (the robot's /joint_states does not carry the real right jaw).
#   ffw_smtm_controller [extra launch args...]      e.g.  ffw_smtm_controller smtm_parts_frame:=mujoco
# Needs the detector publishing /detection/live/* on the same ROS domain (or /dev/shm/smmt_live_cam0_out on this PC).
# Display only: the parts are not obstacles for the IK / auto-unstick.
#   FFW_MPC=0 ffw_smtm_controller                   # disable background SMTM MPC daemon
#   FFW_MPC_DRY=1 ffw_smtm_controller               # run MPC in dry-run (no EE commands)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-30}
MPC_PID=""
SHADOW_PID=""
# Shadow IK (never commands the robot): the MPC asks it at lock whether the approach + path are reachable, so the
# lock check uses the same IK as ffw_ik_solver_teleop (same scene, same collision scale x0.5).
if [ "${FFW_MPC:-1}" = "1" ]; then
  (
    source /opt/ros/jazzy/setup.bash
    source ~/robotis_ws/install/setup.bash
    exec ros2 run ffw_collision_checker ffw_ik_shadow_solver --ros-args \
      -p ik_scene:=scene_inverse_kinematic_smtm.xml -p collision_scale:=0.5 -p tolerance:=0.0001
  ) &
  SHADOW_PID=$!
fi
if [ "${FFW_MPC:-1}" = "1" ] && [ -x /home/lys2/judo/.venv/bin/python ] && [ -f /home/lys2/judo/scripts/smtm_real/safe_insert.py ]; then
  MPC_LIVE_FLAG="--live"
  if [ "${FFW_MPC_DRY:-0}" = "1" ]; then
    MPC_LIVE_FLAG=""
  fi
  (
    source /opt/ros/jazzy/setup.bash
    source ~/robotis_ws/install/setup.bash   # ffw_collision_checker/srv/SolveEePose for the shadow IK client
    exec /home/lys2/judo/.venv/bin/python /home/lys2/judo/scripts/smtm_real/safe_insert.py \
      --backend ros --control iksolver --ros-service $MPC_LIVE_FLAG --mode step  # speed 1.25, contact speed 1.5: safe_insert defaults (12-17)
  ) &
  MPC_PID=$!
  trap 'kill -TERM "$MPC_PID" $SHADOW_PID 2>/dev/null; wait "$MPC_PID" 2>/dev/null' EXIT INT TERM
  echo "[ffw_smtm_controller] SMTM MPC daemon started (pid=$MPC_PID, ${MPC_LIVE_FLAG:-DRY RUN}, 60 N guard -> SpaceMouse)"
fi
FFW_MODE_NAME=ffw_smtm_controller bash "$(dirname "$(readlink -f "$0")")/ffw_spacemouse_controller.sh" \
  smtm_parts_topic:=/detection/live smtm_parts_shm:=smmt_live_cam0 "$@"
