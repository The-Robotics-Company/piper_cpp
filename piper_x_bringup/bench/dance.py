#!/usr/bin/env python3
"""A short dance to exercise every joint: smooth sines around a raised pose, eased in and out.
Every frame is checked against the joint limits and a fingertip clearance before anything moves.

    dance.py            # check, then dance
    dance.py --check    # check only
"""
import argparse, math, sys
import numpy as np
import pick_lib as pl

POSE = np.radians([0, 55, -45, 0, 0, 0])          # arm raised in front
#               J1    J2    J3    J4    J5    J6   (deg amplitude, Hz, phase)
MOVES = [(20, 0.25, 0.0), (8, 0.5, 0.0), (10, 0.5, math.pi), (15, 0.5, 0.5), (20, 0.25, 1.0), (15, 0.5, 0.0)]
DURATION, EASE, RATE = 20.0, 3.0, 100.0
MIN_TIP_Z, MAX_SPEED = 0.08, math.radians(50)


def frame(t):
    env = min(1.0, t / EASE, (DURATION - t) / EASE)
    env = 0.5 - 0.5 * math.cos(math.pi * max(0.0, env))
    return POSE + np.array([math.radians(a) * env * math.sin(2 * math.pi * f * t + ph) for a, f, ph in MOVES])


def check(kin):
    ts = np.arange(0, DURATION + 1e-9, 1.0 / RATE)
    qs = np.array([frame(t) for t in ts])
    lo_ok = np.all(qs >= kin.lo + 0.02) and np.all(qs <= kin.hi - 0.02)
    tipz = min(kin.tip(q)[2] for q in qs[::5])
    vmax = np.max(np.abs(np.diff(qs, axis=0))) * RATE
    print(f"limits ok {lo_ok}, lowest fingertip {tipz:.3f} m, peak joint speed {math.degrees(vmax):.0f} deg/s")
    return lo_ok and tipz >= MIN_TIP_Z and vmax <= MAX_SPEED


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    a = ap.parse_args()
    kin = pl.Kin()
    if not check(kin):
        print("dance fails the safety check"); return 1
    if a.check:
        return 0
    import rclpy
    from std_msgs.msg import Float64MultiArray
    rclpy.init()
    arm = pl.Arm()
    ok, low = pl.path_clear(kin, arm.q, POSE, MIN_TIP_Z)
    if not ok:
        print(f"path to the start pose dips to {low:.3f} m"); return 1
    print("to start pose"); arm.move(POSE, speed_deg=20)
    print("dancing")
    n = int(DURATION * RATE)
    for k in range(n + 1):
        arm.arm_pub.publish(Float64MultiArray(data=list(frame(k / RATE))))
        arm.spin(1.0 / RATE)
    arm.move(POSE, speed_deg=20)
    print("back home"); arm.move(np.zeros(6), speed_deg=20)
    print("done, at deg", np.round(np.degrees(arm.q), 1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
