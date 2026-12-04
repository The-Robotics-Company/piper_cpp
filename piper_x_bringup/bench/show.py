#!/usr/bin/env python3
"""Showcase: every joint and the gripper. A timeline of smooth segments around a raised pose,
checked offline (limits, fingertip clearance, speed) before anything moves, with tracking logged.

    show.py --check | show.py
"""
import argparse, math, sys
import numpy as np
import pick_lib as pl

D = math.radians
POSE = np.array([0, D(55), D(-45), 0, 0, 0])
RATE, MIN_TIP_Z, MAX_SPEED = 100.0, 0.08, D(70)


def bump(t, t0, t1):
    """0 outside [t0, t1], smooth 0->1->0 inside."""
    if t <= t0 or t >= t1:
        return 0.0
    return math.sin(math.pi * (t - t0) / (t1 - t0)) ** 2


def sine(t, t0, t1, amp, hz, ph=0.0):
    return bump(t, t0, t1) * amp * math.sin(2 * math.pi * hz * (t - t0) + ph)


# (start, end) of each act, seconds
SWEEP, SOLO, CLAP, FINALE, END = (0, 14), (14, 32), (32, 42), (42, 56), 56
SOLO_AMP = [D(45), D(15), D(20), D(35), D(45), D(60)]


def arm_raw(t):
    q = POSE.copy()
    # Act 1: wide left-right sweeps with the wrist counter-twisting
    q[0] += sine(t, *SWEEP, D(60), 1 / 7)
    q[5] -= sine(t, *SWEEP, D(30), 1 / 7)
    q[4] += sine(t, *SWEEP, D(20), 2 / 7)
    # Act 2: each joint alone, one flourish of 3 s
    for j in range(6):
        t0 = SOLO[0] + 3 * j
        q[j] += sine(t, t0, t0 + 3, SOLO_AMP[j], 1 / 3)
    # Act 3: wave while the gripper claps
    q[3] += sine(t, *CLAP, D(25), 0.5)
    q[0] += sine(t, *CLAP, D(25), 0.2)
    # Act 4: everything together
    q += np.array([sine(t, *FINALE, a, hz, ph) for a, hz, ph in
                   [(D(40), 0.3, 0), (D(10), 0.6, 0), (D(12), 0.6, math.pi), (D(25), 0.6, 0.7), (D(30), 0.3, 1.2), (D(40), 0.6, 0)]])
    return q


def _scale():
    ts = np.arange(0, END + 1e-9, 1 / RATE)
    dev = np.array([arm_raw(t) for t in ts]) - POSE
    peak = np.abs(np.diff(dev, axis=0)).max(axis=0) * RATE
    return np.minimum(1.0, D(65) / np.maximum(peak, 1e-9))


SCALE = _scale()


def arm(t):
    return POSE + SCALE * (arm_raw(t) - POSE)


def gripper(t):
    if CLAP[0] + 1 <= t < CLAP[1] - 1:
        return 0.005 if int((t - CLAP[0] - 1) / 1.33) % 2 else 0.065   # clap: closed / open
    if FINALE[0] <= t < FINALE[1]:
        return 0.035 + 0.03 * math.sin(2 * math.pi * 0.6 * (t - FINALE[0]))
    return 0.04


def check(kin):
    ts = np.arange(0, END + 1e-9, 1 / RATE)
    qs = np.array([arm(t) for t in ts])
    lim = bool(np.all(qs >= kin.lo + 0.02) and np.all(qs <= kin.hi - 0.02))
    tipz = min(kin.tip(q)[2] for q in qs[::5])
    v = np.abs(np.diff(qs, axis=0)) * RATE
    print("amplitude scale per joint:", np.round(SCALE, 2).tolist())
    print(f"{END} s, limits ok {lim}, lowest fingertip {tipz:.3f} m, peak speed per joint (deg/s):",
          np.round(np.degrees(v.max(axis=0))).astype(int).tolist())
    return lim and tipz >= MIN_TIP_Z and v.max() <= MAX_SPEED


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    a = ap.parse_args()
    kin = pl.Kin()
    if not check(kin):
        print("fails the safety check"); return 1
    if a.check:
        return 0
    import rclpy
    from std_msgs.msg import Float64MultiArray
    rclpy.init()
    bot = pl.Arm()
    if not pl.path_clear(kin, bot.q, POSE, MIN_TIP_Z)[0]:
        print("path to the start pose too low"); return 1
    print("to start pose"); bot.move(POSE, speed_deg=25)
    err = np.zeros(6)
    lag = 0.03  # compare with the command 30 ms earlier (CPV servo delay)
    for k in range(int(END * RATE) + 1):
        t = k / RATE
        bot.arm_pub.publish(Float64MultiArray(data=list(arm(t))))
        if k % 5 == 0:
            bot.grip_pub.publish(Float64MultiArray(data=[gripper(t)]))
        bot.spin(1 / RATE)
        if t > lag:
            err = np.maximum(err, np.abs(bot.q - arm(t - lag)))
        if k % int(RATE * 7) == 0:
            print(f"t={t:4.0f}s  gripper {bot.grip:.3f} m")
    print("max tracking error per joint (deg):", np.round(np.degrees(err), 1).tolist())
    bot.gripper(0.04, wait=1.0)
    bot.move(POSE, speed_deg=25)
    print("home"); bot.move(np.zeros(6), speed_deg=25)
    print("done at deg", np.round(np.degrees(bot.q), 1).tolist())
    return 0


if __name__ == "__main__":
    sys.exit(main())
