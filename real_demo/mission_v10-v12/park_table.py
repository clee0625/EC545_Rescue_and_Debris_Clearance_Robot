#!/usr/bin/env python3
"""
park_table.py - LanderPi: survey (survey_lidar.py) -> drive to the cube's table -> square up and park at the table
edge nearest the cube, so the cube is inside the arm's reach. Ends with a close-range camera look at the cube.

Steps
  1. survey_lidar.run_survey: which table has the cube (camera), where the tables are (lidar)
  2. fit_table: 25 cm square fitted to the table's lidar points -> table centre + yaw (odom frame)
  3. choose the edge nearest the cube; STAGE = 0.45 m out from that edge, facing it
     (path goes around the table if the straight line would cross it). While driving, the turntable keeps the
     camera on the cube and every frame refines the cube estimate (CubeTracker).
  4. at STAGE: refit the table (closer = better) + close camera look -> refined cube, re-choose the edge
  5. PARK: robot front CLEARANCE from the edge, centred on the cube along the edge (mecanum strafes)
  6. report the cube position in the robot / arm frame (input for the pick); taken from the STAGE look, because
     from the parked pose the cube is below the look pose's field of view
Interfaces (same as the real robot): controller/cmd_vel, odom (ODOM_TOPIC; real-robot topic not verified yet), /scan,
/servo_controller, /controller_manager/joint_states, /ascamera/camera_publisher/rgb0/{image,camera_info}.

Run (WSL, sim):  source ~/hiwonder_msgs_ws/install/setup.bash ; python3 park_table.py     (real robot: --wall)
"""
import math, threading, time
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import survey_lidar as S

TABLE = 0.25                     # m, table top edge (generate_mission_env.py)
FRONT = 0.1087                   # m, robot front (bumper) ahead of base_link centre (measured footprint)
CLEARANCE = 0.03                 # m, bumper-to-table gap when parked
STAGE_DIST = 0.45                # m, staging distance from the edge
AROUND_R = 0.55                  # m, radius for driving around the table
V_MAX, W_MAX = 0.22, 1.1         # m/s, rad/s
POS_TOL, YAW_TOL = 0.01, math.radians(1.5)


def to_odom(n, p):
    """robot-frame point -> odom frame"""
    c, s = math.cos(n.yaw), math.sin(n.yaw)
    return np.array([n.pos[0] + c * p[0] - s * p[1], n.pos[1] + s * p[0] + c * p[1]])


def to_robot(n, p):
    dx, dy = p[0] - n.pos[0], p[1] - n.pos[1]
    c, s = math.cos(n.yaw), math.sin(n.yaw)
    return np.array([c * dx + s * dy, -s * dx + c * dy])


def scan_points(n):
    sc = n.scan; pts = []
    for i, r in enumerate(sc.ranges):
        if math.isfinite(r) and sc.range_min <= r <= 13.4:
            a = sc.angle_min + i * sc.angle_increment
            pts.append((S.LIDAR_X + r * math.cos(a), r * math.sin(a)))
    return np.array(pts) if pts else np.zeros((0, 2))


def fit_table(n, guess_odom, radius=0.35):
    """Fit a TABLE x TABLE square to the lidar points near guess_odom. Returns (centre_odom, yaw) or None."""
    pts = scan_points(n)
    if len(pts) == 0:
        return None
    po = np.array([to_odom(n, p) for p in pts])
    sel = po[np.linalg.norm(po - guess_odom, axis=1) < radius]
    if len(sel) < 4:
        return None
    best = None
    for deg in np.arange(0, 90, 0.5):                     # min-area enclosing rectangle over candidate yaws
        a = math.radians(deg); R = np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]])
        q = sel @ R.T
        lo_, hi_ = q.min(0), q.max(0)
        # every point should lie on one of the 4 bounding lines of a rectangle at this yaw
        res = np.minimum.reduce([np.abs(q[:, 0] - lo_[0]), np.abs(q[:, 0] - hi_[0]),
                                 np.abs(q[:, 1] - lo_[1]), np.abs(q[:, 1] - hi_[1])])
        score = float(res.mean())
        if best is None or score < best[0] - 1e-6:
            best = (score, a, lo_, hi_)
    _, a, lo, hi = best
    R = np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]])
    rob = R @ np.array(n.pos)                              # robot position in the table-aligned frame
    centre = np.zeros(2)
    for k in range(2):
        if hi[k] - lo[k] >= 0.7 * TABLE:                   # both ends of this side seen
            centre[k] = (lo[k] + hi[k]) / 2
        else:                                              # only the face toward the robot -> centre is behind it
            face = (lo[k] + hi[k]) / 2
            centre[k] = face + math.copysign(TABLE / 2, face - rob[k])
    return R.T @ centre, a


def edges(centre, yaw):
    """4 edges: (midpoint, outward normal angle) in odom"""
    out = []
    for k in range(4):
        na = yaw + k * math.pi / 2
        out.append((centre + TABLE / 2 * np.array([math.cos(na), math.sin(na)]), na))
    return out


def edge_for_cube(centre, yaw, cube):
    """edge whose outward normal points most toward the cube (cube is near that edge)"""
    v = cube - centre
    return max(edges(centre, yaw), key=lambda e: v[0] * math.cos(e[1]) + v[1] * math.sin(e[1]))


def drive_to(n, x, y, yaw, v_max=V_MAX, timeout=60.0, tick=None):
    """Holonomic go-to-pose in odom (mecanum). Returns True when within tolerance. tick() is called every cycle."""
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if tick:
            tick()
        dx, dy = x - n.pos[0], y - n.pos[1]
        dyaw = S.wrap(yaw - n.yaw)
        if math.hypot(dx, dy) < POS_TOL and abs(dyaw) < YAW_TOL:
            n.cmd.publish(Twist()); return True
        c, s = math.cos(n.yaw), math.sin(n.yaw)
        bx, by = c * dx + s * dy, -s * dx + c * dy             # error in the robot frame
        k = min(1.0, v_max / max(1e-6, 1.5 * math.hypot(bx, by)))
        t = Twist()
        t.linear.x, t.linear.y = 1.5 * bx * k, 1.5 * by * k
        t.angular.z = max(-W_MAX, min(W_MAX, 2.0 * dyaw))
        n.cmd.publish(t); time.sleep(0.03)
    n.cmd.publish(Twist()); return False


def path_around(n, centre, goal):
    """waypoints on a circle around the table if the straight line would cross it"""
    p0 = np.array(n.pos); d = goal - p0; L = float(np.linalg.norm(d))
    if L < 1e-6:
        return [goal]
    s = np.clip(np.dot(centre - p0, d) / L ** 2, 0, 1)
    if np.linalg.norm(p0 + s * d - centre) > 0.30:
        return [goal]
    a0 = math.atan2(p0[1] - centre[1], p0[0] - centre[0]); a1 = math.atan2(goal[1] - centre[1], goal[0] - centre[0])
    da = S.wrap(a1 - a0); steps = max(1, int(abs(da) / math.radians(45)))
    return [centre + AROUND_R * np.array([math.cos(a0 + da * i / steps), math.sin(a0 + da * i / steps)]) for i in range(1, steps)] + [goal]


def look_cube(n, target_robot):
    """aim the camera at a robot-frame point, return the cube position (robot frame) or None"""
    j1 = S.j1_to_look_at(*target_robot)
    if abs(j1) > S.J1_LIMIT:
        return None
    hits = []
    for ts, img in n.aim(j1):
        b = S.blue_blob(img)
        if b:
            p = S.pixel_to_robot(b[0], b[1], n.info, n.j1_at(ts))
            if p is not None:
                hits.append(p[:2])
    return np.mean(hits, axis=0) if hits else None


class CubeTracker:
    """While the base drives: turntable keeps the camera on the cube; every new frame refines the cube estimate
    (odom frame), weighted toward close-range frames (smaller error)."""
    MAX_JUMP = 0.30          # m, ignore detections this far from the current estimate
    AIM_EVERY = 0.15         # s sim, turntable command rate
    AIM_DEADBAND = math.radians(2)

    def __init__(self, n, cube_o, odom_hist):
        self.n, self.cube_o, self.hist = n, np.array(cube_o, float), odom_hist
        self.sw, self.sp = 0.0, np.zeros(2)                  # weighted sum
        self.last_ts, self.last_aim_t, self.last_j1 = 0.0, -1.0, None
        self.hits = 0

    def pose_at(self, t):
        h = self.hist
        if not h:
            return None
        i = min(range(len(h)), key=lambda k: abs(h[k][0] - t))
        return h[i][1:]

    def tick(self):
        n = self.n
        fr = [f for f in n.frames if f[0] > self.last_ts]
        if fr:
            ts, img = fr[-1]; self.last_ts = ts
            b = S.blue_blob(img)
            pose = self.pose_at(ts)
            if b and pose:
                p = S.pixel_to_robot(b[0], b[1], n.info, n.j1_at(ts))
                if p is not None:
                    x, y, yaw = pose
                    c, s = math.cos(yaw), math.sin(yaw)
                    po = np.array([x + c * p[0] - s * p[1], y + s * p[0] + c * p[1]])
                    if np.linalg.norm(po - self.cube_o) < self.MAX_JUMP:
                        w = 1.0 / max(math.hypot(p[0] - S.AXIS_X, p[1]), 0.2) ** 2
                        self.sw += w; self.sp += w * po; self.hits += 1
                        self.cube_o = self.sp / self.sw
        now = n.now()
        if now - self.last_aim_t >= self.AIM_EVERY:
            j1 = S.j1_to_look_at(*to_robot(n, self.cube_o))
            j1 = max(-S.J1_LIMIT, min(S.J1_LIMIT, j1))
            if self.last_j1 is None or abs(j1 - self.last_j1) > self.AIM_DEADBAND:
                n.arm(j1, 0.25); self.last_j1 = j1
            self.last_aim_t = now


def main():
    rclpy.init()
    n = S.Survey(); ex = SingleThreadedExecutor(); ex.add_node(n)
    odom_hist = []                                       # (t, x, y, yaw) for matching camera frames to poses

    def on_odom_hist(m):
        q = m.pose.pose.orientation
        odom_hist.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y,
                          math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))
        del odom_hist[:-400]
    n.create_subscription(Odometry, S.ODOM_TOPIC, on_odom_hist, 50)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        if not S.wait_ready(n):
            return
        sv = S.run_survey(n)
        if sv is None:
            return
        n.wait(0.3)
        cube_o, guess_o = to_odom(n, sv["cube"]), to_odom(n, sv["table"])
        fit = fit_table(n, guess_o)
        if fit is None:
            print("table fit failed"); return
        centre, tyaw = fit
        print("table fit: centre odom (%.3f, %.3f), yaw %.0f deg" % (centre[0], centre[1], math.degrees(tyaw)))

        for phase in ("STAGE", "PARK"):
            mid, na = edge_for_cube(centre, tyaw, cube_o)
            nrm = np.array([math.cos(na), math.sin(na)]); tang = np.array([-nrm[1], nrm[0]])
            along = float(np.clip(np.dot(cube_o - mid, tang), -0.08, 0.08))      # cube offset along the edge
            dist = STAGE_DIST if phase == "STAGE" else FRONT + CLEARANCE
            goal = mid + along * tang + dist * nrm
            gyaw = S.wrap(na + math.pi)                                          # face the table
            print("-> %s: edge normal %.0f deg, cube %.3f m along it, goal odom (%.3f, %.3f) yaw %.0f deg" % (
                phase, math.degrees(na), along, goal[0], goal[1], math.degrees(gyaw)))
            tracker = CubeTracker(n, cube_o, odom_hist) if phase == "STAGE" else None
            if tracker is None:
                n.arm(0.0, 1.0)                                                  # final creep: turntable forward
            for wp in (path_around(n, centre, goal) if phase == "STAGE" else [goal]):
                last = wp is not None and np.allclose(wp, goal)
                ok = drive_to(n, wp[0], wp[1], gyaw if last else math.atan2(centre[1] - n.pos[1], centre[0] - n.pos[0]),
                              v_max=V_MAX if phase == "STAGE" else 0.06, tick=tracker.tick if tracker else None)
                if not ok:
                    print("   drive timeout"); return
            n.wait(0.5)
            if phase == "STAGE":                                                 # refine table + cube from close
                if tracker.hits:
                    cube_o = tracker.cube_o
                    print("   tracked cube while driving: %d detections -> cube odom (%.3f, %.3f)" % (
                        tracker.hits, cube_o[0], cube_o[1]))
                fit = fit_table(n, centre)
                if fit:
                    centre, tyaw = fit
                    print("   refit: centre odom (%.3f, %.3f), yaw %.0f deg" % (centre[0], centre[1], math.degrees(tyaw)))
                c = look_cube(n, to_robot(n, cube_o))
                if c is not None:
                    cube_o = to_odom(n, c)
                    print("   close look: cube odom (%.3f, %.3f)" % (cube_o[0], cube_o[1]))

        # from the parked pose the cube is too close / below the look pose's view, so use the STAGE close look
        c = to_robot(n, cube_o)
        n.arm(0.0, 1.0)
        print("\n==== parked ====  robot odom (%.3f, %.3f) yaw %.1f deg" % (n.pos[0], n.pos[1], math.degrees(n.yaw)))
        print("cube (from the close look) in robot frame: x %+.3f y %+.3f  | arm frame (IK): x %+.3f y %+.3f" % (
            c[0], c[1], c[0] - S.AXIS_X, c[1]))
    except KeyboardInterrupt:
        pass
    finally:
        n.cmd.publish(Twist())
        ex.shutdown(); n.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
