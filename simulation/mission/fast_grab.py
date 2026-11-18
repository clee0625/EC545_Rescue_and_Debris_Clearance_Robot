#!/usr/bin/env python3
"""
fast_grab.py - LanderPi "fast" approach: survey -> table fit -> ONE continuous drive (waypoints are passed without
stopping, around the table if needed) to the edge nearest the cube, camera tracking the cube all the way -> stop as
soon as the cube is within arm reach. No staging stop, no squaring (turntable + mecanum make it unnecessary).
(park_table.py stays as the careful fallback.)
v1 (2026-10-29) drove straight at the cube and hit the table when the cube was on the far side -> v2: path from the
edge nearest the cube + obstacle check on the whole robot outline in the moving direction.
v3: camera gaze with joints 1-4 (gaze.py) so the cube stays in view down to the grab position.
v4: then picks the cube (pick.py: Hiwonder IK service + servo_controller). --no-pick stops after the approach.
v5: table re-fit every second; turning is blocked when it would sweep the outline into an obstacle; status lines.

Stop rules
  - REACH:  cube centre GRAB_R in front of the turntable axis, robot facing the cube
  - SAFETY: a remembered lidar point closer than SAFE_MARGIN to the robot outline in the moving direction (points are
            kept in odom because the MS200 is blind closer than 0.1 m)
Ends by reporting the cube in the robot and arm (IK) frame. Look-down measurement + pick come next.

Interfaces as on the real robot (odom topic for the real robot not verified yet - S.ODOM_TOPIC).
Run (WSL, sim):  source ~/hiwonder_msgs_ws/install/setup.bash ; python3 fast_grab.py     (real robot: --wall)
"""
import math, threading, time
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import survey_lidar as S
import park_table as P
import gaze as G
import pick as PK
from sensor_msgs.msg import JointState

GRAB_R = 0.12                    # m, cube centre ahead of the turntable axis when stopping (reach ~0.07-0.17 m)
V_MAX, W_MAX = 0.40, 1.4         # m/s, rad/s
V_MIN = 0.03                     # m/s, crawl speed at the end
HALF_W = 0.0867 + 0.01           # m, robot half width (+1 cm) for the bumper zone
POS_TOL, YAW_TOL = 0.015, math.radians(3)
REACH_MAX = 0.15                 # m, stop as soon as the cube is this close to the turntable axis (IK reach ~0.17)
EDGE_GAP = 0.035                  # m, final run: table this close to the outline -> stop here ("EDGE"; was a stall)
TIMEOUT = 30.0                   # s (sim time in the sim, wall time with --wall)


LENGTH_BACK = 0.148               # m, robot rear behind base_link centre (measured footprint)
SAFE_MARGIN = 0.02               # m, obstacle closer than this to the robot outline in the moving direction -> stop
FINAL_RUN = 0.12                 # m, last straight stretch along the edge normal (was 0.30: robot backed away first)
PASS_TOL = 0.08                  # m, waypoint counts as passed (no stop) when this close
REFIT_EVERY = 1.0                # s, table re-fit from fresh lidar during the approach
P.AROUND_R = 0.40                # m, circle for going around the table (table half-diagonal 0.18 + robot ~0.1 + margin)
IN_FRONT_LAT = 0.20              # m, robot within this of the edge's centre line (and outside the table) = already in front


class Obstacles:
    """Lidar points remembered in odom (tables don't move; the MS200 is blind closer than 0.1 m)."""

    def __init__(self, n):
        self.n, self.mem = n, np.zeros((0, 2))

    def update(self):
        pts = P.scan_points(self.n)
        if len(pts):
            near = pts[np.hypot(pts[:, 0], pts[:, 1]) < 0.8]
            if len(near):
                c, s_ = math.cos(self.n.yaw), math.sin(self.n.yaw)
                po = np.c_[self.n.pos[0] + c * near[:, 0] - s_ * near[:, 1], self.n.pos[1] + s_ * near[:, 0] + c * near[:, 1]]
                self.mem = np.vstack([self.mem, po])[-800:]

    def clearance(self, vx, vy):
        """smallest gap between the robot outline and a remembered point lying in the moving direction (m)"""
        if not len(self.mem):
            return float("inf")
        c, s_ = math.cos(self.n.yaw), math.sin(self.n.yaw)
        d = self.mem - np.array(self.n.pos)
        x, y = c * d[:, 0] + s_ * d[:, 1], -s_ * d[:, 0] + c * d[:, 1]           # robot frame
        gx = np.maximum(np.maximum(x - P.FRONT, -LENGTH_BACK - x), 0)             # gap outside the footprint box
        gy = np.maximum(np.abs(y) - HALF_W, 0)
        gap = np.hypot(gx, gy)
        sp = math.hypot(vx, vy)
        ahead = (x * vx + y * vy) / sp > 0 if sp > 1e-6 else np.ones(len(x), bool)   # only points we move toward
        return float(gap[ahead].min()) if ahead.any() else float("inf")


def _footprint_gap(x, y):
    gx = np.maximum(np.maximum(x - P.FRONT, -LENGTH_BACK - x), 0)
    gy = np.maximum(np.abs(y) - HALF_W, 0)
    return np.hypot(gx, gy)


def rotation_blocked(obstacles, dyaw):
    """True if turning by dyaw would bring the robot outline closer than SAFE_MARGIN to a remembered point
    (rotation sweeps the corners sideways - v2 got stuck pressing its side into a table corner)"""
    n = obstacles.n
    if not len(obstacles.mem):
        return False
    c, s_ = math.cos(n.yaw), math.sin(n.yaw)
    d = obstacles.mem - np.array(n.pos)
    x, y = c * d[:, 0] + s_ * d[:, 1], -s_ * d[:, 0] + c * d[:, 1]
    cr, sr = math.cos(-dyaw), math.sin(-dyaw)
    xr, yr = cr * x - sr * y, sr * x + cr * y                   # points as seen after the turn
    now_gap, new_gap = _footprint_gap(x, y), _footprint_gap(xr, yr)
    worse = new_gap < now_gap - 1e-4
    return bool(np.any(worse & (new_gap < SAFE_MARGIN)))


def plan(n, centre, tyaw, cube_o):
    """approach pose (odom) + waypoints: from the edge nearest the cube, around the table if needed"""
    mid, na = P.edge_for_cube(centre, tyaw, cube_o)
    nrm = np.array([math.cos(na), math.sin(na)])
    goal = cube_o + (S.AXIS_X + GRAB_R) * nrm               # arm axis GRAB_R from the cube, along the normal
    entry = goal + FINAL_RUN * nrm
    wps = P.path_around(n, centre, entry)                   # around the table if the line would cross it
    return wps + [goal], S.wrap(na + math.pi)


def approach(n, tracker, obstacles, centre, tyaw, refit=True):
    """follow the waypoints without stopping, end facing the cube with it GRAB_R ahead of the turntable axis.
    refit: re-fit the table from fresh lidar every REFIT_EVERY s (closer = more accurate)."""
    t0 = n.now(); k = 0; wps, _ = plan(n, centre, tyaw, tracker.cube_o)
    t_fit = t_log = t0
    while n.now() - t0 < TIMEOUT:
        tracker.tick(); obstacles.update()
        if refit and n.now() - t_fit > REFIT_EVERY:
            f = P.fit_table(n, centre, radius=0.35); t_fit = n.now()
            if f is not None and np.linalg.norm(f[0] - centre) < 0.15:
                centre, tyaw = f
                if hasattr(tracker, "from_table"):                 # drop spot follows the refit table
                    tracker.cube_o = tracker.from_table(centre, tyaw)
        fresh, _ = plan(n, centre, tyaw, tracker.cube_o)     # entry + goal follow the live cube estimate
        wps = wps[:-2] + fresh[-2:]
        k = min(k, len(wps) - 1)
        tgt = wps[k]; last = k == len(wps) - 1
        d = np.array(tgt) - np.array(n.pos); dist = float(np.linalg.norm(d))
        cr = P.to_robot(n, tracker.cube_o)
        face = math.atan2(cr[1], cr[0] - S.AXIS_X)          # keep facing the cube (camera + final pose)
        mid, na = P.edge_for_cube(centre, tyaw, tracker.cube_o)
        nrm = np.array([math.cos(na), math.sin(na)]); rel = np.array(n.pos) - mid
        in_front = float(np.dot(rel, nrm)) > P.FRONT and abs(float(rel[0] * -nrm[1] + rel[1] * nrm[0])) < IN_FRONT_LAT
        if in_front and not last:                           # already in front of the right edge: go straight in
            k = len(wps) - 1; continue
        if not last and dist < PASS_TOL:
            k += 1; continue
        cube_axis = math.hypot(cr[0] - S.AXIS_X, cr[1])
        if last and abs(face) < YAW_TOL and (dist < POS_TOL or cube_axis <= REACH_MAX):
            n.cmd.publish(Twist()); return "REACH"
        v = V_MAX if not last else max(V_MIN, min(V_MAX, 1.5 * dist))
        c, s_ = math.cos(n.yaw), math.sin(n.yaw)
        bx, by = (c * d[0] + s_ * d[1]) / max(dist, 1e-6), (-s_ * d[0] + c * d[1]) / max(dist, 1e-6)
        vx, vy = v * bx, v * by
        gap = obstacles.clearance(vx, vy)
        if gap < SAFE_MARGIN:
            n.cmd.publish(Twist()); return "SAFETY (obstacle %.3f m from the robot outline)" % gap
        if last and abs(face) < YAW_TOL and gap < EDGE_GAP:       # can't get closer: stop at the table edge
            n.cmd.publish(Twist()); return "EDGE (table %.3f m ahead, cube %.3f m from the axis)" % (gap, cube_axis)
        scale = min(1.0, max(0.2, (gap - SAFE_MARGIN) / 0.10))     # slow down near obstacles
        t = Twist(); t.linear.x, t.linear.y = vx * scale, vy * scale
        w = max(-W_MAX, min(W_MAX, 2.0 * face))
        blocked = rotation_blocked(obstacles, w * 0.15)            # would the next ~0.15 s of turning hit something?
        t.angular.z = 0.0 if blocked else w
        n.cmd.publish(t)
        if n.now() - t_log > 2.0:
            t_log = n.now()
            print("   [approach] target %s, %.3f m away | facing error %+.0f deg | obstacle %.3f m%s | table (%.3f, %.3f) %.0f deg" % (
                "final" if last else "waypoint %d/%d" % (k + 1, len(wps)), dist, math.degrees(face), gap,
                " | TURN BLOCKED" if blocked else "", centre[0], centre[1], math.degrees(tyaw)))
        time.sleep(0.03)
    n.cmd.publish(Twist()); return "TIMEOUT"


def save_png(rgb, path):
    """minimal PNG writer (no extra packages)"""
    import zlib, struct
    h, w, _ = rgb.shape
    raw = b"".join(b"\x00" + rgb[r].astype(np.uint8).tobytes() for r in range(h))
    chunk = lambda t, d: struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xffffffff)
    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
                + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


def main():
    rclpy.init()
    n = S.Survey(); ex = SingleThreadedExecutor(); ex.add_node(n)
    odom_hist = []

    def on_odom_hist(m):
        q = m.pose.pose.orientation
        odom_hist.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y,
                          math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))
        del odom_hist[:-400]
    n.create_subscription(Odometry, S.ODOM_TOPIC, on_odom_hist, 50)
    joint_hist = []                                       # (t, [pulses 1..5]) for the camera pose at each frame
    n.create_subscription(JointState, "/controller_manager/joint_states", G.joint_history_cb(joint_hist), 50)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        if not S.wait_ready(n):
            return
        t_start = n.now()
        sv = S.run_survey(n)
        if sv is None:
            return
        tracker = G.GazeTracker(n, P.to_odom(n, sv["cube"]), odom_hist, joint_hist, P.to_robot, P.to_odom, S.blue_blob)
        obstacles = Obstacles(n); obstacles.update()
        fit = P.fit_table(n, P.to_odom(n, sv["table"]))
        if fit is None:
            print("table fit failed"); return
        centre, tyaw = fit
        print("table fit: centre odom (%.3f, %.3f), yaw %.0f deg" % (centre[0], centre[1], math.degrees(tyaw)))
        t_drive = n.now()
        reason = approach(n, tracker, obstacles, centre, tyaw)
        t_meas = n.now(); h0 = tracker.hits
        while n.now() - t_meas < 1.0:                     # standing still: a few close-range frames, camera aimed down
            tracker.tick(); time.sleep(0.02)
        print("final close-range look: %d more detections" % (tracker.hits - h0))
        if n.frames:
            save_png(n.frames[-1][1], "last_frame.png")
            jp = joint_hist[-1][1] if joint_hist else None
            print("saved the last camera image to last_frame.png | arm pulses %s" % ([int(p) for p in jp] if jp else "-"))
        c = P.to_robot(n, tracker.cube_o)
        print("\n==== approach: %s ====  drive %.1f s, total %.1f s (sim) | %d tracked detections" % (
            reason, n.now() - t_drive, n.now() - t_start, tracker.hits))
        print("robot odom (%.3f, %.3f) yaw %.1f deg | nearest obstacle %.3f m from the outline" % (
            n.pos[0], n.pos[1], math.degrees(n.yaw), obstacles.clearance(0.0, 0.0)))
        print("cube in robot frame: x %+.3f y %+.3f | arm frame (IK): x %+.3f y %+.3f (%.3f m from the axis)" % (
            c[0], c[1], c[0] - S.AXIS_X, c[1], math.hypot(c[0] - S.AXIS_X, c[1])))
        if reason == "REACH" and "--no-pick" not in __import__("sys").argv:
            t_pick = n.now()
            ok = PK.Picker(n).pick(c)
            print("==== pick %s ==== (%.1f s sim) | whole run %.1f s" % ("done" if ok else "FAILED", n.now() - t_pick, n.now() - t_start))
    except KeyboardInterrupt:
        pass
    finally:
        n.cmd.publish(Twist())
        ex.shutdown(); n.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
