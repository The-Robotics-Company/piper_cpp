#!/usr/bin/env python3
"""Generate pyagxarm_reference_frames.h from AgileX's official Python SDK pyAgxArm.

Test tooling only: the library never runs Python, and the generated header is committed, so
the tests need neither this script nor network access. Regenerate only when moving the pin.

    git clone https://github.com/agilexrobotics/pyAgxArm.git /tmp/pyAgxArm
    git -C /tmp/pyAgxArm checkout d90e234ba8e408cfa964b38aa9120b3131fc9f85
    python3 -m pip install --target /tmp/pyagxarm_deps python-can typing_extensions
    PYTHONPATH=/tmp/pyagxarm_deps python3 generate_pyagxarm_reference.py --pyagxarm /tmp/pyAgxArm

Covers the PiPER-X command encoders for every Piper firmware profile (default, v183, v188,
v189): move_mit, move_cpv_pos and move_cpv_vel on all six joints. Each driver comes from
pyAgxArm's own factory (create_agx_arm_config + AgxArmFactory.create_arm), so model and
firmware-specific sign flips, clamps, torque scaling and packing are pyAgxArm's. The CAN bus is
replaced by a recorder, and its duplicate-frame throttle is bypassed so every frame is seen.

pyAgxArm's software joint limits are enabled (set_joint_limits_enabled(True)), because
piper_cpp's ArmProfile always clamps positions to the joint limits; with them disabled
(pyAgxArm's default) it clamps MIT and CPV positions to +-12.5 rad instead.

Only command frames are kept (0x15A-0x15F MIT, 0x181-0x186 CPV): the 0x151 mode frames the
driver sends first (auto motion mode) are dropped. pyAgxArm sends the first CPV 'po' frame of
each joint twice after a mode change; the two copies are identical and recorded once.
"""

import argparse
import math
import subprocess
import sys
from pathlib import Path

PINNED_COMMIT = "d90e234ba8e408cfa964b38aa9120b3131fc9f85"
OUTPUT = Path(__file__).with_name("pyagxarm_reference_frames.h")
PROFILES = ("default", "v183", "v188", "v189")
COMMAND_IDS = set(range(0x15A, 0x160)) | set(range(0x181, 0x187))


class RecordingComm:
    """Stands in for pyAgxArm's CAN comm object and keeps every frame it is asked to send."""

    def __init__(self):
        self.sent = []

    def send(self, msg):
        self.sent.append((msg.arbitration_id, bytes(msg.data)))

    def get_channel(self):
        return "recorder"


def mit_values(joint, b, c):
    """(p_des, v_des, kp, kd, t_ff): zero, signs, mid-range, joint limits, beyond every clamp."""
    values = [
        (0.0, 0.0, 0.0, 0.0, 0.0),
        (0.0, 0.0, 10.0, 0.8, 0.0),
        (0.5, 1.0, 10.0, 0.8, 1.0),
        (-0.5, -1.0, 50.0, -1.5, -1.0),
        (1.234, -3.21, 123.4, 2.5, 3.3),
        (-1.0, 2.5, 250.0, -2.5, -7.5),
        (0.25, -0.75, 33.3, 1.1, 5.0),
        (-0.3, 12.0, 499.0, 4.9, -12.0),
        (0.1, -44.0, 1.0, -4.9, 15.0),
        # Beyond every joint limit and every MIT field range.
        (3.5, 50.0, 600.0, 6.0, 40.0),
        (-3.5, -50.0, -1.0, -6.0, -40.0),
        (13.0, 45.0, 500.0, 5.0, 100.0),
        (-13.0, -45.0, 0.0, -5.0, -100.0),
    ]
    # Torque at, just inside and beyond each firmware family's per-joint clamp.
    for limit in (8.0 * b * c, 8.0 * c, 16.0 * c):
        values += [
            (0.0, 0.0, 10.0, 0.8, limit),
            (0.0, 0.0, 10.0, 0.8, -limit),
            (0.0, 0.0, 10.0, 0.8, 0.999 * limit),
            (0.0, 0.0, 10.0, 0.8, -1.001 * limit),
        ]
    return values


CPV_POSITIONS = (0.0, 0.5, -0.5, 1.0, -1.2, 1.5, -1.55, 2.0, -2.0, 2.6, -2.9, 3.0, 3.5, -3.5, 12.0, -12.0,
                 1e-4, -1e-4, 0.123456789)
# 0.0025 and -0.0005 rad/s scale to exact ties (2.5 and -0.5 in the wire unit, 0.001 rad/s).
CPV_VELOCITIES = (0.0, 0.1, -0.1, 0.5, -1.0, 2.0, -3.14159, 10.0, -10.0, 1e-4, 0.0035, 0.0025, -0.0005)


def cpp_double(x):
    return repr(float(x))


def cpp_frame(can_id, data):
    padded = list(data) + [0] * (8 - len(data))
    return "{0x%03X, %d, {%s}}" % (can_id, len(data), ", ".join("0x%02X" % b for b in padded))


def load(pyagxarm_path):
    head = subprocess.run(["git", "-C", str(pyagxarm_path), "rev-parse", "HEAD"], check=True, capture_output=True,
                          text=True).stdout.strip()
    if head != PINNED_COMMIT:
        sys.exit(f"pyAgxArm checkout is at {head}, expected {PINNED_COMMIT}")
    sys.path.insert(0, str(pyagxarm_path))
    from pyAgxArm.api.agx_arm_factory import AgxArmFactory, create_agx_arm_config

    return AgxArmFactory, create_agx_arm_config


def make_driver(factory, make_config, profile):
    driver = factory.create_arm(make_config("piper_x", firmeware_version=profile))
    driver.set_joint_limits_enabled(True)
    driver._ctx.comm = RecordingComm()
    driver._ctx.should_send_tx_frame = lambda frame: True
    return driver


def record(driver, call):
    driver._ctx.comm.sent.clear()
    call()
    return [(i, d) for i, d in driver._ctx.comm.sent if i in COMMAND_IDS]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--pyagxarm", type=Path, required=True, help="pyAgxArm checkout at the pinned commit")
    factory, make_config = load(ap.parse_args().pyagxarm)

    import contextlib
    import io

    rows = []
    counts = {}
    for profile in PROFILES:
        driver = make_driver(factory, make_config, profile)
        b_table = driver._config["joint_torque_b"]
        c_table = driver._config["joint_torque_c"]
        cases = []
        for joint in range(1, 7):
            for v in mit_values(joint, b_table[joint - 1], c_table[joint - 1]):
                cases.append(("Mit", joint, v, lambda j=joint, v=v: driver.move_mit(j, *v)))
            for pos in CPV_POSITIONS:
                cases.append(("CpvPos", joint, (pos,), lambda j=joint, p=pos: driver.move_cpv_pos(j, p)))
            for vel in CPV_VELOCITIES:
                cases.append(("CpvVel", joint, (vel,), lambda j=joint, v=vel: driver.move_cpv_vel(j, v)))
        for kind, joint, args, call in cases:
            # pyAgxArm prints a warning for every clamped input; the frames are what matter here.
            with contextlib.redirect_stdout(io.StringIO()):
                frames = record(driver, call)
            if kind == "CpvPos" and len(frames) == 2 and frames[0] == frames[1]:
                frames = frames[:1]
            assert len(frames) == 1, (profile, kind, joint, args, frames)
            padded = list(args) + [0.0] * (5 - len(args))
            rows.append("    {\"%s\", Kind::%s, %d, {%s}, %s}," % (
                profile, kind, joint, ", ".join(cpp_double(a) for a in padded), cpp_frame(*frames[0])))
            counts[profile] = counts.get(profile, 0) + 1

    OUTPUT.write_text(f"""// Generated by generate_pyagxarm_reference.py from AgileX's pyAgxArm; do not edit.
// https://github.com/agilexrobotics/pyAgxArm at commit {PINNED_COMMIT}.
#pragma once

#include <cstdint>

namespace pyagxarm_reference
{{

inline constexpr const char *kPyAgxArmCommit = "{PINNED_COMMIT}";

struct Frame
{{
    uint32_t can_id;
    uint8_t dlc;
    uint8_t data[8];
}};

enum class Kind
{{
    Mit,    ///< move_mit(joint, p_des, v_des, kp, kd, t_ff)
    CpvPos, ///< move_cpv_pos(joint, pos)
    CpvVel, ///< move_cpv_vel(joint, vel)
}};

/// One PiPER-X driver call: `profile` is pyAgxArm's firmware profile name, `args` the call's
/// physical inputs after the joint (zero-padded), `frame` the one command frame it sent.
struct Case
{{
    const char *profile;
    Kind kind;
    int joint;
    double args[5];
    Frame frame;
}};

inline constexpr Case kCases[] = {{
{chr(10).join(rows)}
}};

}} // namespace pyagxarm_reference
""")
    print(f"wrote {OUTPUT}: {len(rows)} cases, " + ", ".join(f"{p}={n}" for p, n in counts.items()))


if __name__ == "__main__":
    main()
