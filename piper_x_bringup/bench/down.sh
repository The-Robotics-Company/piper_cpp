#!/usr/bin/env bash
# Stop the stack: the drives stay enabled on their last target.
for p in $(pgrep -x ros2_control_no) $(pgrep -x robot_state_pub) $(pgrep -x ros2) $(pgrep -x spawner); do kill -INT "$p" 2>/dev/null; done
sleep 3
for p in $(pgrep -x ros2_control_no) $(pgrep -x robot_state_pub); do kill -9 "$p" 2>/dev/null; done
