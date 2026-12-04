#!/usr/bin/env python3
"""Move the arm smoothly to joint targets (degrees) through arm_position_controller (CPV).

    move_to.py 0 0 0 0 0 0            # home
    move_to.py --speed 20 10 30 -40 0 20 0
"""
import argparse, math, sys, time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

JOINTS = [f"joint{i}" for i in range(1, 7)]
RATE = 100.0

class Mover(Node):
    def __init__(self):
        super().__init__("bench_move_to")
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
            rclpy.spin_once(self, timeout_sec=0.005)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("deg", type=float, nargs=6)
    ap.add_argument("--speed", type=float, default=17.0, help="peak joint speed, deg/s")
    a = ap.parse_args()
    rclpy.init()
    n = Mover()
    end = time.time() + 5
    while n.q is None and time.time() < end:
        n.spin_for(0.1)
    if n.q is None:
        print("no /joint_states"); return 1
    start, goal = list(n.q), [math.radians(d) for d in a.deg]
    dist = max(abs(g - s) for g, s in zip(goal, start))
    duration = max(1.0, 2.0 * dist / math.radians(a.speed))  # cosine profile peaks at 2x mean speed
    steps = int(duration * RATE)
    for k in range(1, steps + 1):
        s = 0.5 - 0.5 * math.cos(math.pi * k / steps)
        n.pub.publish(Float64MultiArray(data=[x + (y - x) * s for x, y in zip(start, goal)]))
        n.spin_for(1.0 / RATE)
    for _ in range(int(0.8 * RATE)):
        n.pub.publish(Float64MultiArray(data=goal)); n.spin_for(1.0 / RATE)
    err = [math.degrees(q - g) for q, g in zip(n.q, goal)]
    print("reached deg:", " ".join(f"{math.degrees(x):7.2f}" for x in n.q),
          "| error deg:", " ".join(f"{e:+.2f}" for e in err))
    n.destroy_node(); rclpy.shutdown()

if __name__ == "__main__":
    sys.exit(main())
