#!/usr/bin/env bash
# Start the PiPER-X stack in the background (hardware active, no controllers). Log: /tmp/bringup.log
source ~/ws/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
setsid nohup ros2 launch piper_x_bringup piper_x.launch.py can_interface:=can0 start_controllers:=false "$@" \
  > /tmp/bringup.log 2>&1 < /dev/null &
