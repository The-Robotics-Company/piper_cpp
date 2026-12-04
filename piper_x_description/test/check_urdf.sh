#!/usr/bin/env bash
# Expand a xacro with the given args and check the URDF parses and has the expected joints.
set -euo pipefail
xacro_file="$1"; shift
out="$(mktemp --suffix=.urdf)"
trap 'rm -f "$out"' EXIT
xacro "$xacro_file" "$@" > "$out"
check_urdf "$out" > /dev/null
# Every arm joint and the gripper must carry a ros2_control entry.
for j in joint1 joint2 joint3 joint4 joint5 joint6 gripper; do
  grep -Eq "<joint name=\"([a-z]+_)?${j}\">" "$out" || { echo "missing ros2_control joint ${j}" >&2; exit 1; }
done
