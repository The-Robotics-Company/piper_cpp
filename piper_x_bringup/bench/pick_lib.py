"""Raw pick-and-place toolkit for the bench: PiPER-X kinematics (Pinocchio, our URDF), smooth
joint moves through arm_position_controller, gripper commands, wrist-camera capture and simple
colour detection. No calibration files: the camera is used uncalibrated (visual servoing)."""
import math, time
import cv2
import numpy as np
import pinocchio as pin
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

JOINTS = [f"joint{i}" for i in range(1, 7)]
FINGERTIP = 0.138          # m from gripper_base along its z axis (from the finger mesh)
RATE = 100.0


class Kin:
    def __init__(self, urdf="/tmp/piper_x.urdf"):
        self.m = pin.buildModelFromUrdf(urdf)
        self.d = self.m.createData()
        self.f = self.m.getFrameId("gripper_base")
        self.iq = [self.m.joints[self.m.getJointId(j)].idx_q for j in JOINTS]
        self.iv = [self.m.joints[self.m.getJointId(j)].idx_v for j in JOINTS]
        self.lo = self.m.lowerPositionLimit[self.iq]
        self.hi = self.m.upperPositionLimit[self.iq]

    def full(self, q6):
        q = pin.neutral(self.m)
        q[self.iq] = q6
        return q

    def fk(self, q6):
        pin.framesForwardKinematics(self.m, self.d, self.full(q6))
        return self.d.oMf[self.f].copy()

    def tip(self, q6):
        T = self.fk(q6)
        return T.translation + T.rotation[:, 2] * FINGERTIP

    def ik(self, target, q0, iters=300):
        """Damped least squares to a gripper_base pose; returns q6 or None."""
        q6 = np.array(q0, dtype=float)
        for _ in range(iters):
            q = self.full(q6)
            pin.framesForwardKinematics(self.m, self.d, q)
            err = pin.log6(self.d.oMf[self.f].actInv(target)).vector
            if np.linalg.norm(err[:3]) < 5e-4 and np.linalg.norm(err[3:]) < 5e-3:
                return q6
            J = pin.computeFrameJacobian(self.m, self.d, q, self.f, pin.LOCAL)[:, self.iv]
            dq = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), err)
            q6 = np.clip(q6 + 0.5 * dq, self.lo, self.hi)
        return None


DOWN = np.array([[-1, 0, 0], [0, 1, 0], [0, 0, -1]], dtype=float)  # tool z down, jaws open along world y


def down_pose(x, y, z, yaw):
    """gripper_base pose with the tool axis straight down, turned by yaw about the vertical."""
    Rz = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
    return pin.SE3(Rz @ DOWN, np.array([x, y, z]))


class Arm(Node):
    def __init__(self):
        super().__init__("bench_pick")
        self.q = None
        self.grip = None
        self.create_subscription(JointState, "/joint_states", self._js, 10)
        self.arm_pub = self.create_publisher(Float64MultiArray, "/arm_position_controller/commands", 10)
        self.grip_pub = self.create_publisher(Float64MultiArray, "/gripper_controller/commands", 10)
        end = time.time() + 5
        while self.q is None and time.time() < end:
            self.spin(0.1)
        if self.q is None:
            raise RuntimeError("no /joint_states")

    def _js(self, m):
        p = dict(zip(m.name, m.position))
        if all(j in p for j in JOINTS):
            self.q = np.array([p[j] for j in JOINTS])
        self.grip = p.get("gripper", self.grip)

    def spin(self, t):
        end = time.time() + t
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.005)

    def move(self, goal, speed_deg=15.0, settle=0.6):
        start = self.q.copy()
        goal = np.asarray(goal, dtype=float)
        dist = float(np.max(np.abs(goal - start)))
        dur = max(0.8, 2.0 * dist / math.radians(speed_deg))
        n = int(dur * RATE)
        for k in range(1, n + 1):
            s = 0.5 - 0.5 * math.cos(math.pi * k / n)
            self.arm_pub.publish(Float64MultiArray(data=list(start + (goal - start) * s)))
            self.spin(1.0 / RATE)
        for _ in range(int(settle * RATE)):
            self.arm_pub.publish(Float64MultiArray(data=list(goal)))
            self.spin(1.0 / RATE)
        return self.q.copy()

    def gripper(self, width, wait=1.5):
        for _ in range(int(wait * 20)):
            self.grip_pub.publish(Float64MultiArray(data=[float(width)]))
            self.spin(0.05)
        return self.grip


def path_clear(kin, q_from, q_to, min_tip_z=0.06, steps=40):
    """Lowest fingertip height along a joint-space straight line."""
    low = min(kin.tip(q_from + (q_to - q_from) * k / steps)[2] for k in range(steps + 1))
    return low >= min_tip_z, low


class Cam:
    def __init__(self, dev="/dev/video0"):
        self.cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(3, 640)
        self.cap.set(4, 480)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    def grab(self, flush=6):
        for _ in range(flush):
            ok, f = self.cap.read()
        if not ok:
            raise RuntimeError("camera read failed")
        return f


def find_green(img, min_area=150):
    """Largest green blob: (cx, cy, area, angle_deg, rect) or None."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (40, 90, 60), (85, 255, 255))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    cs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cs = [c for c in cs if cv2.contourArea(c) >= min_area]
    if not cs:
        return None
    c = max(cs, key=cv2.contourArea)
    M = cv2.moments(c)
    rect = cv2.minAreaRect(c)
    return M["m10"] / M["m00"], M["m01"] / M["m00"], cv2.contourArea(c), rect[2], rect


def annotate(img, det, target=None, path="/tmp/view.jpg"):
    out = img.copy()
    if det:
        box = cv2.boxPoints(det[4]).astype(int)
        cv2.drawContours(out, [box], 0, (0, 0, 255), 2)
        cv2.circle(out, (int(det[0]), int(det[1])), 5, (0, 0, 255), -1)
    if target is not None:
        cv2.drawMarker(out, (int(target[0]), int(target[1])), (255, 0, 255), cv2.MARKER_CROSS, 30, 2)
    cv2.imwrite(path, out)


def find_fingertips(img):
    """Tips of the two dark fingers entering from the bottom of the image: ((x,y),(x,y)) or None."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 0, 0), (180, 255, 60))
    mask[: img.shape[0] // 3] = 0
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))
    cs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    cs = sorted(cs, key=cv2.contourArea, reverse=True)
    tips = []
    for c in cs:
        if cv2.contourArea(c) < 2000:
            break
        pts = c[:, 0, :]
        top = pts[pts[:, 1].argmin()]
        tips.append((float(top[0]), float(top[1])))
    if len(tips) == 1:
        # One merged blob (fingers joined through the dark wrist): take the topmost point of
        # each half.
        pts = max(cs, key=cv2.contourArea)[:, 0, :]
        mid = np.median(pts[:, 0])
        tips = []
        for half in (pts[pts[:, 0] < mid], pts[pts[:, 0] >= mid]):
            top = half[half[:, 1].argmin()]
            tips.append((float(top[0]), float(top[1])))
    if len(tips) < 2:
        return None
    tips = sorted(tips[:2])
    return tips[0], tips[1]


class Servo:
    """Cartesian moves with the tool pointing down, and an image Jacobian (pixels per metre)."""

    def __init__(self, kin, arm, cam, yaw=0.0):
        self.k, self.arm, self.cam, self.yaw = kin, arm, cam, yaw
        T = kin.fk(arm.q)
        self.p = T.translation.copy()
        self.J = None

    def goto(self, p, speed=10.0):
        q = self.k.ik(down_pose(p[0], p[1], p[2], self.yaw), self.arm.q)
        if q is None:
            raise RuntimeError(f"no IK for {np.round(p, 3)}")
        if np.max(np.abs(q - self.arm.q)) > math.radians(40):
            raise RuntimeError("IK jumped to a different branch")
        self.arm.move(q, speed_deg=speed, settle=0.4)
        self.p = np.array(p, dtype=float)

    def look(self):
        img = self.cam.grab(8)
        return img, find_green(img)

    def probe(self, step=0.02):
        """Estimate d(pixel)/d(x,y) by two small moves."""
        _, d0 = self.look()
        base = self.p.copy()
        cols = []
        for axis in (0, 1):
            p = base.copy()
            p[axis] += step
            self.goto(p)
            _, d = self.look()
            cols.append([(d[0] - d0[0]) / step, (d[1] - d0[1]) / step])
            self.goto(base)
        self.J = np.array(cols).T
        return self.J
