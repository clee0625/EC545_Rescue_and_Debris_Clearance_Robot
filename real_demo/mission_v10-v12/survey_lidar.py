#!/usr/bin/env python3
"""
survey_lidar.py - LanderPi survey, lidar-guided:
  1. /scan -> table candidates (clusters)
  2. for each table (nearest first): aim the TURNTABLE so the wrist camera looks at it; if the table is outside the
     turntable range (+-120 deg) the BASE turns toward it first
  3. blue blob in the camera image -> cube position on the table-top plane; the table nearest to it holds the cube
Uses only real-robot interfaces: /scan, /servo_controller, /controller_manager/joint_states,
/ascamera/camera_publisher/rgb0/{image,camera_info}, controller/cmd_vel, odom (sim: ground truth; real robot: set
ODOM_TOPIC to Hiwonder's odometry topic - not verified yet).

Geometry measured in the sim on 2026-10-29 (survey steps 1-2): look pose [j1, 500, 300, 275, 500]; camera 14.8 deg
below horizontal, 0.2424 m above base_link, 0.1358 m from the turntable axis (x 0.0446 m); higher joint1 pulse = left.

Run (WSL, sim):  source ~/hiwonder_msgs_ws/install/setup.bash ; python3 survey_lidar.py      (real robot: --wall)
"""
import math, sys, threading, time
from bisect import bisect_left
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.executors import SingleThreadedExecutor
from rclpy.clock import Clock, ClockType
from sensor_msgs.msg import Image, CameraInfo, JointState, LaserScan
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from servo_controller_msgs.msg import ServosPosition, ServoPosition

USE_SIM_TIME = "--wall" not in sys.argv
ODOM_TOPIC = "odom"
LOOK = [500, 500, 300, 275, 500]
RAD_PER_PULSE = 240.0 / 360.0 * 2.0 * math.pi / 1000.0
J1_LIMIT = math.radians(115)                      # aim inside the +-120 deg servo range
AXIS_X, CAM_R, CAM_Z, CAM_ELEV = 0.0446, 0.1358, 0.2424, math.radians(-14.8)
CUBE_Z = 0.115 - 0.054                            # cube centre above base_link (m)
LIDAR_X = 0.0730                                  # lidar_frame ahead of base_link (m), URDF
CLUSTER_GAP, CLUSTER_MIN = 0.10, 4
TABLE_SIZE_MAX = 0.6                              # m, bigger clusters are walls etc., not tables
CUBE_ON_TABLE = 0.45  # was 0.35; the survey's distance error (+12-15 %) nearly rejected a real cube                              # m, cube estimate must be this close to a table centroid
TURN_RATE, TURN_TOL = 1.2, math.radians(2)        # rad/s, base turn
FRAMES_PER_LOOK = 3
MIN_BLUE_PX = 12
BLUE_MIN, BLUE_DOM = 40, 0.7         # cube colour rule (see blue_blob); check on the real camera


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Survey(Node):
    def __init__(self):
        super().__init__("survey_lidar",
                         parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, USE_SIM_TIME)])
        self.servo = self.create_publisher(ServosPosition, "/servo_controller", 1)
        self.cmd = self.create_publisher(Twist, "controller/cmd_vel", 10)
        self.info = self.scan = self.yaw = self.pos = None
        self.j1_hist, self.frames = [], []
        self.create_subscription(CameraInfo, "/ascamera/camera_publisher/rgb0/camera_info", lambda m: setattr(self, "info", m), 10)
        self.create_subscription(Image, "/ascamera/camera_publisher/rgb0/image", self.on_img, 10)
        self.create_subscription(JointState, "/controller_manager/joint_states", self.on_js, 50)
        self.create_subscription(LaserScan, "/scan", lambda m: setattr(self, "scan", m), 10)
        self.create_subscription(Odometry, ODOM_TOPIC, self.on_odom, 10)

    # ---------- inputs ----------
    def on_js(self, m):
        if "joint1" in m.name:
            self.j1_hist.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.position[m.name.index("joint1")]))
            self.j1_hist = self.j1_hist[-2000:]

    def on_img(self, m):
        ch = 3 if m.encoding in ("rgb8", "bgr8") else 4
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, : m.width * ch].reshape(m.height, m.width, ch)[:, :, :3]
        if m.encoding.startswith("bgr"):
            a = a[:, :, ::-1]
        self.frames.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, a.copy()))
        self.frames = self.frames[-20:]

    def on_odom(self, m):
        q = m.pose.pose.orientation
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pos = (m.pose.pose.position.x, m.pose.pose.position.y)

    # ---------- helpers ----------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def wait(self, s):
        t0 = self.now()
        while self.now() - t0 < s:
            time.sleep(0.01)

    def j1(self):
        return self.j1_hist[-1][1] if self.j1_hist else None

    def j1_at(self, t):
        h = self.j1_hist
        i = bisect_left([x[0] for x in h], t)
        if i <= 0 or i >= len(h):
            return h[min(max(i, 0), len(h) - 1)][1]
        (t0, a0), (t1, a1) = h[i - 1], h[i]
        return a0 + (a1 - a0) * (t - t0) / max(t1 - t0, 1e-9)

    def arm(self, j1_rad, dur):
        pulses = [500 + j1_rad / RAD_PER_PULSE] + LOOK[1:]
        m = ServosPosition(); m.duration = float(dur); m.position_unit = "pulse"
        m.position = [ServoPosition(id=i + 1, position=float(p)) for i, p in enumerate(pulses)]
        self.servo.publish(m)

    def aim(self, j1_rad):
        """Turntable to j1_rad (fast), wait until it is there, return fresh frames taken there."""
        d = abs(j1_rad - (self.j1() or 0.0))
        dur = 0.25 + d / math.radians(300)                   # ~300 deg/s plus a short ramp
        self.arm(j1_rad, dur)
        t0 = self.now()
        while abs((self.j1() or 0.0) - j1_rad) > math.radians(1.5) and self.now() - t0 < dur + 2.0:
            time.sleep(0.01)
        t_ok = self.now() + 0.1
        while sum(1 for t, _ in self.frames if t > t_ok) < FRAMES_PER_LOOK and self.now() - t_ok < 3.0:
            time.sleep(0.02)
        return [(t, f) for t, f in self.frames if t > t_ok]

    def turn_base(self, angle):
        """Turn the base in place by angle (rad) using odom yaw."""
        if self.yaw is None:
            print("   no odom - cannot turn the base"); return False
        goal = wrap(self.yaw + angle)
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        while abs(wrap(goal - self.yaw)) > TURN_TOL:
            e = wrap(goal - self.yaw)
            t = Twist(); t.angular.z = math.copysign(min(TURN_RATE, max(0.15, 2.0 * abs(e))), e)
            self.cmd.publish(t); time.sleep(0.03)
        self.cmd.publish(Twist()); self.wait(0.3)
        return True


def blue_blob(rgb):
    """Centre (u, v) and pixel count of the blue cube. Rule: blue clearly dominant ((b - max(r, g)) / b > BLUE_DOM)
    and not black (b > BLUE_MIN). Tuned 2026-10-29 on a sim close-up where the cube is shaded: cube (6,18,80) and
    (2,6,46) pass, navy floor (9,29,48) does not. The first rule (b > 120) missed the shaded cube."""
    r, g, b = (rgb[:, :, k].astype(np.int32) for k in range(3))
    dom = (b - np.maximum(r, g)) / np.maximum(b, 1)
    mask = (b > BLUE_MIN) & (dom > BLUE_DOM)
    n = int(mask.sum())
    if n < MIN_BLUE_PX:
        return None
    vs, us = np.nonzero(mask)
    return float(us.mean()), float(vs.mean()), n


def cam_pos(j1):
    return np.array([AXIS_X + CAM_R * math.cos(j1), CAM_R * math.sin(j1), CAM_Z])


def pixel_to_robot(u, v, info, j1):
    fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
    xn, yn = (u - cx) / fx, (v - cy) / fy
    ce, se = math.cos(CAM_ELEV), math.sin(CAM_ELEV)
    f = np.array([ce * math.cos(j1), ce * math.sin(j1), se])
    right = np.array([math.sin(j1), -math.cos(j1), 0.0])
    up = np.cross(right, f)
    ray = f + xn * right - yn * up
    if ray[2] >= -1e-6:
        return None
    c = cam_pos(j1)
    return c + (CUBE_Z - c[2]) / ray[2] * ray


def j1_to_look_at(x, y):
    """Turntable angle so the camera (offset from the axis) points at (x, y)."""
    th = math.atan2(y, x - AXIS_X)
    for _ in range(5):
        c = cam_pos(th)
        th = math.atan2(y - c[1], x - c[0])
    return th


def lidar_tables(scan):
    pts = []
    for i, r in enumerate(scan.ranges):
        if math.isfinite(r) and scan.range_min <= r <= 13.4:
            a = scan.angle_min + i * scan.angle_increment
            pts.append((LIDAR_X + r * math.cos(a), r * math.sin(a)))
    clusters, cur = [], []
    for p in pts:
        if cur and math.dist(p, cur[-1]) > CLUSTER_GAP:
            clusters.append(cur); cur = []
        cur.append(p)
    if cur:
        clusters.append(cur)
    if len(clusters) > 1 and math.dist(clusters[0][0], clusters[-1][-1]) <= CLUSTER_GAP:
        clusters[0] = clusters.pop() + clusters[0]
    out = []
    for c in clusters:
        c = np.array(c)
        if len(c) >= CLUSTER_MIN and np.linalg.norm(c.max(0) - c.min(0)) <= TABLE_SIZE_MAX:
            out.append(c.mean(axis=0))
    return sorted(out, key=lambda p: math.hypot(*p))


def rot(p, a):
    return np.array([p[0] * math.cos(a) - p[1] * math.sin(a), p[0] * math.sin(a) + p[1] * math.cos(a)])


def wait_ready(n, timeout=15):
    t0 = time.monotonic()
    while n.info is None or n.scan is None or not n.j1_hist or n.yaw is None or (USE_SIM_TIME and n.now() == 0):
        if time.monotonic() - t0 > timeout:
            print("missing camera_info / scan / joint_states / odom / clock - sim playing and launch running?")
            return False
        time.sleep(0.1)
    return True


def run_survey(n):
    """Returns None, or dict with cube / table / drop table positions in the CURRENT robot frame."""
    s0 = n.now()
    n.arm(n.j1() or 0.0, 1.0); n.wait(1.2)                         # look pose, turntable where it is
    tables = lidar_tables(n.scan)
    print("lidar: %d table candidate(s)" % len(tables))
    for i, t in enumerate(tables):
        print("   T%d  x %+.2f y %+.2f  (%.2f m at %+.0f deg)" % (i, t[0], t[1], math.hypot(*t), math.degrees(math.atan2(t[1], t[0]))))
    if not tables:
        print("no tables seen by the lidar"); return None
    # look order: tables the turntable can reach first (smallest turntable move), then the ones needing a base turn
    j_now = n.j1() or 0.0
    order = sorted(range(len(tables)), key=lambda k: (abs(j1_to_look_at(*tables[k])) > J1_LIMIT,
                                                      abs(j1_to_look_at(*tables[k]) - j_now)))
    print("look order: " + ", ".join("T%d" % k for k in order))
    base_turn, found = 0.0, None
    for i in order:
        t0 = tables[i]
        t = rot(t0, -base_turn)                                      # table in the current robot frame
        j1 = j1_to_look_at(*t)
        if abs(j1) > J1_LIMIT:                                       # out of turntable reach -> turn the base
            turn = wrap(j1 - math.copysign(math.radians(60), j1))    # leave it 60 deg off-centre for the arm
            print("-> T%d at %+.0f deg is out of turntable reach: base turns %+.0f deg" % (i, math.degrees(j1), math.degrees(turn)))
            if not n.turn_base(turn):
                continue
            base_turn += turn
            t = rot(t0, -base_turn); j1 = j1_to_look_at(*t)
        print("-> look at T%d: turntable %+.0f deg" % (i, math.degrees(j1)))
        frames = n.aim(j1)
        hits = []
        for ts, img in frames:
            b = blue_blob(img)
            if b:
                p = pixel_to_robot(b[0], b[1], n.info, n.j1_at(ts))
                if p is not None:
                    hits.append(p[:2])
        if not hits:
            print("   no blue in %d frame(s)" % len(frames)); continue
        c = np.mean(hits, axis=0)
        d = math.dist(c, t)
        print("   blue in %d/%d frames -> cube at x %+.3f y %+.3f (current robot frame), %.2f m from T%d's centroid" % (
            len(hits), len(frames), c[0], c[1], d, i))
        if d <= CUBE_ON_TABLE:
            found = (i, c, t); break
        print("   too far from T%d - ignored" % i)
    print("==== survey (%.1f s %s time) ====" % (n.now() - s0, "sim" if USE_SIM_TIME else "wall"))
    if found is None:
        print("cube NOT found on any table"); return None
    i, c, t = found
    others = [rot(tt, -base_turn) for k, tt in enumerate(tables) if k != i]
    print("cube on T%d: cube x %+.3f y %+.3f | table centroid x %+.2f y %+.2f (robot frame after %+.0f deg base turn)" % (
        i, c[0], c[1], t[0], t[1], math.degrees(base_turn)))
    if others:
        o = others[0]
        print("drop table at x %+.2f y %+.2f (%.2f m at %+.0f deg)" % (o[0], o[1], math.hypot(*o), math.degrees(math.atan2(o[1], o[0]))))
    return {"cube": c, "table": t, "drop": others[0] if others else None}


def main():
    rclpy.init()
    n = Survey(); ex = SingleThreadedExecutor(); ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        if wait_ready(n):
            run_survey(n)
            n.arm(n.j1() or 0.0, 1.0)
    except KeyboardInterrupt:
        pass
    finally:
        n.cmd.publish(Twist())
        ex.shutdown(); n.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
