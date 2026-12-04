#!/usr/bin/env bash
# Launch on mock hardware, wait for the controllers, then check their states.
set -uo pipefail
export ROS_DOMAIN_ID=$((RANDOM % 100 + 100)) ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
log="$(mktemp)"
ros2 launch piper_x_bringup piper_x.launch.py use_mock_hardware:=true > "$log" 2>&1 &
pid=$!
trap 'kill -INT $pid 2>/dev/null; sleep 2; kill -9 $pid 2>/dev/null; rm -f "$log"' EXIT
for _ in $(seq 60); do
  out="$(ros2 control list_controllers 2>/dev/null || true)"
  # Done once all six are listed and none is still being configured.
  if [[ "$(grep -cE '\s(active|inactive)\s*$' <<<"$out")" -ge 6 ]]; then break; fi
  sleep 1
done
echo "$out"
for c in joint_state_broadcaster arm_controller gripper_controller; do
  grep -Eq "^${c}\s.*\sactive" <<<"$out" || { echo "FAIL: $c not active"; cat "$log"; exit 1; }
done
for c in arm_position_controller arm_compliant_controller arm_effort_controller; do
  grep -Eq "^${c}\s.*\sinactive" <<<"$out" || { echo "FAIL: $c not inactive"; cat "$log"; exit 1; }
done
echo OK
