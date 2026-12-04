#!/usr/bin/env python3
"""Snake: a travelling wave down the arm (J2-J4 are parallel pitch joints), base slither, wrist
roll and a snapping gripper. Checked offline before it moves; amplitudes auto-scaled to the cap.

    snake.py --check | snake.py [--seconds 30]
"""
import argparse, math, sys
import numpy as np
import pick_lib as pl

D = math.radians
POSE = np.array([0, D(50), D(-40), D(-10), 0, 0])
#            J1     J2     J3     J4     J5     J6
AMP = np.array([D(40), D(14), D(28), D(40), D(35), D(45)])
HZ, LAG = 0.6, D(70)                 # wave frequency, phase lag per joint down the arm
RATE, MIN_TIP_Z, CAP = 100.0, 0.08, D(80)


def raw(t, T):
    env = min(1.0, t / 2.5, (T - t) / 2.5)
    env = 0.5 - 0.5 * math.cos(math.pi * max(0.0, env))
    w = 2 * math.pi * HZ * t
    q = POSE.copy()
    q[0] += env * AMP[0] * math.sin(0.5 * w)                 # slow slither left-right
    for j in (1, 2, 3):                                       # the wave through the pitch joints
        q[j] += env * AMP[j] * math.sin(w - j * LAG)
    q[4] += env * AMP[4] * math.sin(w - 4 * LAG)              # head yaw
    q[5] += env * AMP[5] * math.sin(1.5 * w)                  # head roll
    return q


def gripper(t):
    return 0.06 if math.sin(2 * math.pi * 1.2 * t) > 0 else 0.01   # snap snap


def scale(T):
    ts = np.arange(0, T + 1e-9, 1 / RATE)
    dev = np.array([raw(t, T) for t in ts]) - POSE
    peak = np.abs(np.diff(dev, axis=0)).max(axis=0) * RATE
    return np.minimum(1.0, CAP / np.maximum(peak, 1e-9))


def check(kin, T, S):
    qs = np.array([POSE + S * (raw(t, T) - POSE) for t in np.arange(0, T + 1e-9, 1 / RATE)])
    lim = bool(np.all(qs >= kin.lo + 0.02) and np.all(qs <= kin.hi - 0.02))
    tipz = min(kin.tip(q)[2] for q in qs[::4])
    v = np.abs(np.diff(qs, axis=0)).max(axis=0) * RATE
    print("scale", np.round(S, 2).tolist(), "| limits ok", lim, f"| lowest fingertip {tipz:.3f} m",
          "| peak deg/s", np.round(np.degrees(v)).astype(int).tolist())
    return lim and tipz >= MIN_TIP_Z and v.max() <= CAP + 1e-6


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--seconds", type=float, default=30.0)
    a = ap.parse_args()
    T = a.seconds
    kin = pl.Kin()
    S = scale(T)
    if not check(kin, T, S):
        print("fails the safety check"); return 1
    if a.check:
        return 0
    import rclpy
    from std_msgs.msg import Float64MultiArray
    rclpy.init()
    bot = pl.Arm()
    if not pl.path_clear(kin, bot.q, POSE, MIN_TIP_Z)[0]:
        print("path to the start pose too low"); return 1
    bot.move(POSE, speed_deg=30)
    err, glitches = np.zeros(6), 0
    for k in range(int(T * RATE) + 1):
        t = k / RATE
        bot.arm_pub.publish(Float64MultiArray(data=list(POSE + S * (raw(t, T) - POSE))))
        if k % 5 == 0:
            bot.grip_pub.publish(Float64MultiArray(data=[gripper(t)]))
        bot.spin(1 / RATE)
        if t > 0.03:
            e = np.abs(bot.q - (POSE + S * (raw(t - 0.03, T) - POSE)))
            if e.max() > 1.0:
                glitches += 1          # a bogus feedback sample, not tracking
                continue
            err = np.maximum(err, e)
    print("max tracking error per joint (deg):", np.round(np.degrees(err), 1).tolist(), "| glitch samples", glitches)
    bot.gripper(0.04, wait=0.8)
    bot.move(POSE, speed_deg=30)
    bot.move(np.zeros(6), speed_deg=30)
    print("done at deg", np.round(np.degrees(bot.q), 1).tolist())
    return 0


if __name__ == "__main__":
    sys.exit(main())
