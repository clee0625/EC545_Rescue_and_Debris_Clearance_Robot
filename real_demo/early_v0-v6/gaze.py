#!/usr/bin/env python3
"""
gaze.py - camera model + "gaze" for the LanderPi's wrist camera (Aurora930 on link4).

Camera model
  Hiwonder's DH arm model (driver/kinematics/transform.py: base_link 0.152, link1 = link2 = 0.074, joint maps)
  + one fixed camera mount in DH frame 4, calibrated in the sim on 2026-10-29 from two arm poses
  ([600,500,300,275,500] and [600,600,400,200,500]); prediction error 1-2 mm, ~0.6 deg.
  Frames: robot frame R = base_link; arm frame A (DH) = R shifted to the turntable axis (x 0.0446 m) and down so the
  shoulder is at z 0.152 (shoulder measured 0.1006 m above base_link).

Gaze (GazeTracker.tick, called while the base drives)
  joint1 = bearing of the cube from the turntable axis (the camera lies in the arm plane)
  joint2/3/4 = small search around the current pose minimising
     camera-to-cube angle  +  too-close penalty (camera < D_PREF from the cube)  +  posture/move penalties
     with hard limits: Hiwonder IK joint limits, gripper tip >= TIP_CLEAR above the table, camera >= D_MIN from the cube
  every new frame -> cube position with the camera pose at that frame's time (all joints), weighted to close range.
"""
import math, itertools
import numpy as np
from servo_controller_msgs.msg import ServosPosition, ServoPosition

# ---------------- Hiwonder DH model (transform.py) ----------------
BASE, L1, L2, L_TOOL = 0.152, 0.074, 0.074, 0.050 + 0.089
DH = [(0.0, 0.0), (-math.pi / 2, 0.0), (0.0, L1), (0.0, L2), (-math.pi / 2, 0.0)]
MAPS = [[0, 1000, 500, -120, 120, 0], [0, 1000, 500, 30, -210, -90], [0, 1000, 500, 120, -120, 0],
        [0, 1000, 500, 30, -210, -90], [0, 1000, 500, -120, 120, 0]]
RAD_PER_PULSE = 240.0 / 360.0 * 2.0 * math.pi / 1000.0
# pulse limits = Hiwonder IK joint limits (transform.py: joint2 -180..0, joint4 -200..20 deg) converted with the maps
P_LIM = [(21, 979), (125, 875), (0, 1000), (42, 958), (0, 1000)]       # joint1 kept to +-115 deg

# ---------------- frames + calibrated camera mount ----------------
AX, ZOFF = 0.0446, 0.152 - 0.1006                    # A = R + (-AX, 0, +ZOFF)
CAM_R4 = np.array([[0.000559, 0.999007, 0.044548],
                   [0.000257, 0.044548, -0.999007],
                   [-1.0, 0.00057, -0.000232]])      # columns: camera x(right), y(up), z(back) in DH frame 4
CAM_T4 = np.array([0.03569, 0.074634, 0.000758])

# ---------------- gaze tuning ----------------
CUBE_Z = 0.115 - 0.054          # cube centre above base_link (same as survey_lidar)
TABLE_TOP = CUBE_Z - 0.015      # table top above base_link
TIP_CLEAR = 0.06                # m, gripper tip at least this far above the table top
D_PREF, D_MIN = 0.20, 0.12      # m, camera-to-cube distance: prefer >= D_PREF, never < D_MIN
# (offline check: at the grab distance the joint4 limit allows aiming within ~10 deg -> cube stays in view)
STEP, SPAN = 15, 3              # local search: +-SPAN*STEP pulses on joints 2-4
LOOK = [500, 500, 300, 275, 500]


def _dh(P):
    return [math.radians(((x - m[2]) / (m[1] - m[0])) * (m[4] - m[3]) + m[5]) for x, m in zip(P, MAPS)]


def _T(al, a, t):
    ca, sa, ct, st = math.cos(al), math.sin(al), math.cos(t), math.sin(t)
    return np.array([[ct, -st, 0, a], [st * ca, ct * ca, -sa, 0], [st * sa, ct * sa, ca, 0], [0, 0, 0, 1]])


def _frames(P):
    M = np.eye(4); M[2, 3] = BASE; out = []
    for (al, a), t in zip(DH, _dh(P)):
        M = M @ _T(al, a, t); out.append(M)
    return out                                        # frames 1..5 in A


def _toR(p):
    return p + np.array([AX, 0.0, -ZOFF])


def cam_pose(P):
    """camera position (R) and rotation (columns x right, y up, z back) for servo pulses P[0..4]"""
    F4 = _frames(P)[3]
    return _toR(F4[:3, :3] @ CAM_T4 + F4[:3, 3]), F4[:3, :3] @ CAM_R4


def tip_pos(P):
    F5 = _frames(P)[4]
    return _toR(F5[:3, 3] + L_TOOL * F5[:3, 2])


def pixel_to_plane(u, v, info, P, z=CUBE_Z):
    """ray through pixel (u, v) with the camera at pulses P, intersected with the plane z (R). None if parallel/behind."""
    fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
    c, R = cam_pose(P)
    ray = -R[:, 2] + (u - cx) / fx * R[:, 0] - (v - cy) / fy * R[:, 1]
    if ray[2] >= -1e-6:
        return None
    s = (z - c[2]) / ray[2]
    return c + s * ray if s > 0 else None


def _score(P, cube_R, d_moves):
    c, R = cam_pose(P)
    v = np.asarray(cube_R) - c; d = float(np.linalg.norm(v))
    if d < D_MIN or tip_pos(P)[2] < TABLE_TOP + TIP_CLEAR:
        return None, None
    ang = math.acos(max(-1.0, min(1.0, float(np.dot(-R[:, 2], v)) / d)))
    cost = (ang / 0.05) ** 2 + (max(0.0, D_PREF - d) / 0.03) ** 2 \
        + 0.2 * sum(((P[i] - LOOK[i]) / 300.0) ** 2 for i in (1, 2, 3)) + 0.1 * d_moves / 60.0 ** 2
    return cost, ang


def gaze_pose(cube_R, cur):
    """best pulses to look at cube_R: local search around cur; coarse global search if the local one aims badly"""
    j1 = 500 + math.atan2(cube_R[1], cube_R[0] - AX) / RAD_PER_PULSE
    j1 = min(max(j1, P_LIM[0][0]), P_LIM[0][1])

    def search(centre, step, span):
        best = (None, None, None)
        offs = range(-span * step, span * step + 1, step)
        for d2, d3, d4 in itertools.product(offs, offs, offs):
            P = [j1, centre[1] + d2, centre[2] + d3, centre[3] + d4, 500]
            if any(not (lo <= P[i] <= hi) for i, (lo, hi) in enumerate(P_LIM)):
                continue
            mv = sum((P[i] - cur[i]) ** 2 for i in (1, 2, 3))
            c, a = _score(P, cube_R, mv)
            if c is not None and (best[1] is None or c < best[1]):
                best = (P, c, a)
        return best

    P, c, a = search(cur, STEP, SPAN)
    if P is None or a > math.radians(10):                  # stuck -> coarse global, then refine
        G = search([0, 500, 500, 500], 50, 9)
        if G[0] is not None and (P is None or G[1] < c):
            P, c, a = search(G[0], STEP, 2)
    return P


class GazeTracker:
    """While driving: aim the camera (joints 1-4) at the cube estimate; refine the estimate from every new frame."""
    MAX_JUMP, AIM_EVERY = 0.30, 0.15

    def __init__(self, n, cube_o, odom_hist, joint_hist, to_robot, to_odom, blue_blob):
        self.n, self.cube_o = n, np.array(cube_o, float)
        self.oh, self.jh = odom_hist, joint_hist
        self.to_robot, self.to_odom, self.blob = to_robot, to_odom, blue_blob
        self.sw, self.sp, self.hits = 0.0, np.zeros(2), 0
        self.last_ts, self.last_aim = 0.0, -1.0
        self.cmd = None

    @staticmethod
    def _nearest(h, t):
        return min(h, key=lambda e: abs(e[0] - t))[1:] if h else None

    def tick(self):
        n = self.n
        fr = [f for f in n.frames if f[0] > self.last_ts]
        if fr:
            ts, img = fr[-1]; self.last_ts = ts
            b = self.blob(img); pose = self._nearest(self.oh, ts); jp = self._nearest(self.jh, ts)
            if b and pose and jp:
                p = pixel_to_plane(b[0], b[1], n.info, list(jp[0]))
                if p is not None:
                    x, y, yaw = pose; c, s = math.cos(yaw), math.sin(yaw)
                    po = np.array([x + c * p[0] - s * p[1], y + s * p[0] + c * p[1]])
                    if np.linalg.norm(po - self.cube_o) < self.MAX_JUMP:
                        cam = cam_pose(list(jp[0]))[0]
                        w = 1.0 / max(float(np.linalg.norm(np.r_[p[:2], CUBE_Z] - cam)), 0.15) ** 2
                        self.sw += w; self.sp += w * po; self.hits += 1
                        self.cube_o = self.sp / self.sw
        now = n.now()
        if now - self.last_aim >= self.AIM_EVERY and self.jh:
            cur = list(self.cmd) if self.cmd else list(self.jh[-1][1])
            cr = self.to_robot(n, self.cube_o)
            P = gaze_pose([cr[0], cr[1], CUBE_Z], cur)
            if P is not None:
                m = ServosPosition(); m.duration = 0.25; m.position_unit = "pulse"
                m.position = [ServoPosition(id=i + 1, position=float(p)) for i, p in enumerate(P)]
                n.servo.publish(m); self.cmd = P
            self.last_aim = now


def joint_history_cb(hist):
    """subscription callback factory: stores (t, [pulses 1..5]) from /controller_manager/joint_states"""
    names = ["joint1", "joint2", "joint3", "joint4", "joint5"]

    def cb(m):
        d = dict(zip(m.name, m.position))
        if all(k in d for k in names):
            hist.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, [500 + d[k] / RAD_PER_PULSE for k in names]))
            del hist[:-600]
    return cb


if __name__ == "__main__":                           # offline self-test
    c, R = cam_pose([600, 500, 300, 275, 500])
    print("look pose camera (R):", c.round(4), "expected ~(0.1684, 0.0557, 0.2424)")
    c, R = cam_pose([600, 600, 400, 200, 500])
    print("test pose camera (R):", c.round(4), "expected ~(0.0707, 0.0127, 0.3000)")
    cur = LOOK[:]
    for dist in (0.8, 0.5, 0.35, 0.25, 0.165):
        for _ in range(8):
            P = gaze_pose([dist, 0.0, CUBE_Z], cur); cur = P
        cc, RR = cam_pose(P); v = np.array([dist, 0, CUBE_Z]) - cc
        ang = math.degrees(math.acos(np.dot(-RR[:, 2], v) / np.linalg.norm(v)))
        print("cube %.3f m ahead -> pulses %s | camera %.2f m from cube, aim error %.1f deg, tip %.3f m above table" % (
            dist, [int(p) for p in P], np.linalg.norm(v), ang, tip_pos(P)[2] - TABLE_TOP))
