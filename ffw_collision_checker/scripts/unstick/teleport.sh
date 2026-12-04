#!/bin/bash
# teleport the fake robot of sim_unstick.sh to pose N (see poses/)
export ROS_DOMAIN_ID=${SIM_DOMAIN:-77} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/jazzy/setup.bash
ros2 topic pub --once /fake_robot/teleport std_msgs/msg/String "{data: '$1'}" > /dev/null && echo "teleport $1 sent"
