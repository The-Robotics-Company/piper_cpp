#!/usr/bin/env python3
"""Bench step 3: move one joint at a time by a small offset and back, smoothly, through
arm_position_controller (CPV), and report the measured displacement and direction."""
import math, sys, time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

JOINTS = [f"joint{i}" for i in range(1, 7)]
OFFSET = [0.1, 0.1, -0.1, 0.1, 0.1, 0.1]   # J3 sits at its upper limit (0), so it goes down
RAMP, HOLD, RATE = 1.5, 1.0, 100.0

class Steps(Node):
    def __init__(self):
        super().__init__("bench_joint_steps")
        self.q = None
        self.create_subscription(JointState, "/joint_states", self.on_js, 10)
        self.pub = self.create_publisher(Float64MultiArray, "/arm_position_controller/commands", 10)

    def on_js(self, m):
        pos = dict(zip(m.name, m.position))
        if all(j in pos for j in JOINTS):
            self.q = [pos[j] for j in JOINTS]

    def spin_for(self, t):
        end = time.time() + t
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def send(self, q):
        self.pub.publish(Float64MultiArray(data=list(q)))

    def ramp(self, start, goal, duration):
        n = int(duration * RATE)
        for k in range(1, n + 1):
            s = 0.5 - 0.5 * math.cos(math.pi * k / n)   # smooth start and stop
            self.send([a + (b - a) * s for a, b in zip(start, goal)])
            self.spin_for(1.0 / RATE)

def main():
    only = [int(a) for a in sys.argv[1:]] or range(1, 7)
    rclpy.init()
    n = Steps()
    end = time.time() + 5
    while n.q is None and time.time() < end:
        n.spin_for(0.1)
    if n.q is None:
        print("no /joint_states"); return 1
    home = list(n.q)
    print("home deg:", " ".join(f"{math.degrees(x):7.2f}" for x in home))
    for _ in range(50):              # hold home first so the controller starts from here
        n.send(home); n.spin_for(0.01)
    for j in only:
        i = j - 1
        goal = list(home); goal[i] += OFFSET[i]
        n.ramp(home, goal, RAMP)
        for _ in range(int(HOLD * RATE)):
            n.send(goal); n.spin_for(1.0 / RATE)
        reached = n.q[i] - home[i]
        others = max(abs(n.q[k] - home[k]) for k in range(6) if k != i)
        n.ramp(goal, home, RAMP)
        for _ in range(int(HOLD * RATE)):
            n.send(home); n.spin_for(1.0 / RATE)
        back = n.q[i] - home[i]
        ok = reached * OFFSET[i] > 0 and abs(reached - OFFSET[i]) < 0.02
        print(f"J{j}: commanded {math.degrees(OFFSET[i]):+6.2f} deg  reached {math.degrees(reached):+6.2f} deg  "
              f"back {math.degrees(back):+6.2f}  other joints max {math.degrees(others):.2f}  "
              f"{'OK' if ok else 'CHECK'}")
    n.destroy_node(); rclpy.shutdown()

if __name__ == "__main__":
    sys.exit(main())
