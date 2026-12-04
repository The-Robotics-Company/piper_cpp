# Piper CPP

[![ci](https://github.com/The-Robotics-Company/piper_cpp/actions/workflows/ci.yml/badge.svg)](https://github.com/The-Robotics-Company/piper_cpp/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-blue)](https://docs.ros.org/en/jazzy/)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-blue)](piper_cpp/CMakeLists.txt)

- [piper_cpp](piper_cpp) -- C++ SDK for the AgileX Piper 6-DOF arm with gripper. This is a standalone pure C++ library.
- [piper_cpp_ros](piper_cpp_ros) -- A ros2_control hardware interface for the AgileX Piper 6-DOF arm and its optional
parallel-jaw gripper, built on top of `piper_cpp`. Exposes position / velocity / effort state and position commands per
arm joint, plus a 7th prismatic gripper joint when enabled.
- [piper_cpp_moveit](piper_cpp_moveit) -- MoveIt 2 configuration for the AgileX Piper 6-DOF arm. Plans on the arm
alone or, with `with_gripper:=true`, on the arm + gripper together.
- [piper_x_description](piper_x_description) -- URDF and ros2_control xacro for the AgileX PiPER-X (single or
bimanual, prefixed), from AgileX's `agx_arm_urdf`.
- [piper_x_bringup](piper_x_bringup) -- launch file and controller set for one PiPER-X per namespace, plus the
bench scripts used to validate it on hardware.

## PiPER-X (The Robotics Company fork)

This fork adds the PiPER-X and drives it through ros2_control the way the rest of the TRC stack expects:

- **Firmware detected, protocol chosen for you:** `connectPiper()` reads the firmware tag and opens the arm with
  protocol V2 or V3; `ArmProfile` carries the model- and firmware-specific rules (sign flips, torque scaling, joint
  limits) from AgileX's `pyAgxArm`, checked byte for byte against it (`piper_cpp/test/sdk_reference/`).
- **Drive mode from the claimed interfaces:** position only streams CPV targets (the drives' own servo); adding
  velocity, effort, `kp` or `kd`, or claiming effort alone, switches to MIT impedance with host-side gravity
  compensation (Pinocchio). With nothing claimed the arm holds its pose.
- **Safe by default:** activation holds the current pose (never drives to zero), joints are enabled one by one, the
  CPV velocity budget is set and read back, commands are clamped and rate-limited, faults are debounced and stop the
  loop, deactivation never disables the drives (which would drop the arm).
- **Validated on a PiPER-X (firmware S-V1.8-9):** joint directions, gripper, streaming up to 80 deg/s.

```bash
ros2 launch piper_x_bringup piper_x.launch.py can_interface:=can0
ros2 launch piper_x_bringup piper_x.launch.py use_mock_hardware:=true
```

Develop and test without ROS on the host: `.dev/run.sh '<colcon command>'` runs it in a ROS 2 Jazzy container.

[![piper_cpp.gif](https://media.githubusercontent.com/media/justagist/_assets/refs/heads/main/piper_cpp/piper_cpp.gif)](https://media.githubusercontent.com/media/justagist/_assets/refs/heads/main/piper_cpp/piper_cpp.gif)

## Supported protocol versions

The CAN protocol follows the official [`piper_sdk`](https://github.com/agilexrobotics/piper_sdk)
protocol definitions at commit
[`b847e539`](https://github.com/agilexrobotics/piper_sdk/tree/b847e5393a7ce6ff8508d713eca7bdd3a42421b4).
The protocol is chosen by the interface class you construct, or detected from the firmware by `connectPiper()`
(which the ros2_control plugin uses).

| Protocol | Firmware (per `piper_sdk`) | Upstream definition | `piper_cpp` class |
| --- | --- | --- | --- |
| V2 | V1.5-2 up to, not including, V1.8-8 | [`INTERFACE_V2.MD`](https://github.com/agilexrobotics/piper_sdk/blob/b847e5393a7ce6ff8508d713eca7bdd3a42421b4/assets/V2/INTERFACE_V2.MD) | `PiperInterfaceV2` |
| V3 | V1.8-8 and later | [`INTERFACE_V3.MD`](https://github.com/agilexrobotics/piper_sdk/blob/b847e5393a7ce6ff8508d713eca7bdd3a42421b4/assets/V3/INTERFACE_V3.MD), [`CHANGELOG-V3.MD`](https://github.com/agilexrobotics/piper_sdk/blob/b847e5393a7ce6ff8508d713eca7bdd3a42421b4/assets/V3/CHANGELOG-V3.MD) | `PiperInterfaceV3` |

`INTERFACE_V2.MD` itself only says "V1.5-2 and later"; the upper bound comes from the
`piper_sdk` README, which says to use the V3 interface from firmware V1.8-8. On that
firmware V2 misreads at least MOVE M and the MIT commands.

Firmware older than V1.5-2 (the `piper_sdk` 0.0.x line) is not supported. Some V2 features
need newer firmware than V1.5-2 (for example MOVE CPV needs V1.8-1); the method docs say
where. V3 is tested against the Python SDK's encoder and decoder and on a PiPER-X with S-V1.8-9. See
[Protocol V3](piper_cpp/README.md#protocol-v3) for what changes.

## License

MIT -- see [LICENSE](LICENSE).
