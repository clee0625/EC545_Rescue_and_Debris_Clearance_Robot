#!/usr/bin/env python3
"""
clear_lane_v3.py - EC545 mission v3 = v2 + works WITHOUT lane tape (clears a 40 cm corridor), SIMULATION FIRST: drive down the lane, take every cube found inside it out of the lane,
come back, and stop in the target box. Built from what already works: lane_detect.py + estimate.py (camera),
pick.py (Hiwonder IK + servo_controller), park_table.drive_to (odometry go-to-pose).

States (one per FSM block, so the EC545 FSM can take them over):
  LOOK     arm in the boot pose, robot still: one camera frame -> lane (blue lines) + cubes + target (purple line)
  CRUISE   (default) drive CONTINUOUSLY down the lane, steering from every new frame (lateral offset + heading);
           heads for the nearest in-lane cube and slows near it; stops when the cube is within BLIND_X (arm tracking
           takes over) or the purple line is within PARK_SEE. --steps: the old FOLLOW (step STEP m, stop, look)
  APPROACH (default, concurrent) the base drives to the pick spot WHILE the arm keeps the camera on the cube
           (gaze.py, re-aimed every AIM_EVERY s, cube re-measured from every frame with the pose at that frame's
           time); PRE_START from the spot the arm goes to pre-grasp while the base finishes; grasp, close, and the
           lift runs while the base already moves on. --steps: the old aim -> stop -> look -> step version
  PICK     pick.py top-down pick of the cube (the arm turns if the cube is off to the side)
  PLACE    the drop spot is just outside the lane line NEARER to the robot (DROP_OUT beyond the line centre, beside
           the turntable); the robot shifts toward that line (continuously, default) but stays in the lane, the
           camera watches the spot,
           re-measures the line and moves the spot along if another cube is there; the arm reaches out and puts the
           cube down. Then the arm goes back to the boot pose and the mission LOOKs again from where it is (no return)
THE BODY NEVER LEAVES THE LANE: every drive goal is clamped so the robot's footprint (half width HALF_W) stays
inside the lane lines (minus the tape and LANE_MARGIN), with the robot kept parallel to the lane. The lane is
re-measured at every look and remembered in odometry between looks.
  PARK     target (purple) line seen within PARK_SEE m: drive forward until the robot centre is TARGET_IN m past it
  DONE / ABORT
"In the lane" = between the fitted left and right blue lines at the cube's distance, ignoring the green tape.
"At the target" = the purple crossing line measured by the camera; the last part is driven by odometry because the
camera can't see closer than ~0.35 m (sim, boot pose). If the tracked cube is missed LOST_MAX looks in a row, the
approach finishes on the last estimate (odometry).

VERSION v1 (2026-11-19): continuous lane driving (CRUISE); the arm tracks the cube while the base closes in; pre-grasp
while the base finishes; wrist turned so the jaws close on two faces; the lift and the move to the lane edge at the
same time; arm home while the next look starts. v0 (clear_lane_v0.py) is the step-and-look version.
VERSION v2 (2026-11-19, CJ's notes on v1): wheels faster everywhere and never crawling (the real DC motors misbehave
at very low speed: V_MIN_TRACK, V_SLOW), the camera is processed in a background thread so the wheels get a new
command at CONTROL_HZ while the vision works, and the place no longer hesitates: the arm moves to the place pose
during the carry and puts the cube straight down when the base arrives (no slow swing-over, no extra stop); after letting go
the jaws rise straight up LIFT_CLEAR before the arm swings home (it hit the placed cube before).
VERSION v3 (2026-11-19, CJ: a disaster robot decides on its own): at the first look, if lane tape is seen with both
lines it runs exactly like v2 (lane mode). If not, CORRIDOR mode: the path is a CORRIDOR_W (40 cm) band straight
ahead along the start heading; every cube that reaches into it is debris and goes just outside its nearer edge; it
keeps going until no cube has been seen in the corridor for NO_CUBE_DIST of driving ("until no cubes"); then it drives
to the target marker if one was seen (for now the purple crossing line; the team will choose the real marker), else
back to where it started. The body stays inside the corridor all the time.
Route choice (corridor mode): first a SURVEY (the arm camera looks at a fan of floor points SURVEY_AIMS, robot still,
every cube mapped in odometry), then CHOOSE: of the straight routes ROUTE_HEADINGS (-60..+60 deg every 10 deg) the one
with the FEWEST cubes reaching into it (ties: the smallest turn); the robot turns to it and clears it. --truth checks
the choice against build_arena.py's hidden cheapest route (TAPE = False, FIELD = True).
v3 update (2026-11-19, CJ: cross to the other side): the robot starts on one side of a dense debris band and its goal
is the FAR SIDE. Routes are the straight crossings -30..+30 deg (ROUTE_HEADINGS); the one with the fewest cubes wins,
ties -> the smaller turn = the shorter crossing (band across the start heading). After the route is clear (no cube for
NO_CUBE_DIST) it makes sure it is CROSS_MARGIN past the farthest cube mapped on that route and stops there (DONE on the
far side). A target marker, if seen, still wins. It no longer drives back to the start.
v3 update 2 (2026-11-19): the survey mapped only 10 of 64 cubes, because estimate.py keeps ONE cube per colour per
frame. Corridor mode now uses estimate_all.py (every cube of each colour; estimate.py itself unchanged, EC601 uses it)
for the survey AND the cruise. Survey 5 looks at +-50 deg instead of 15 (SURVEY_AIMS), shorter settle (SURVEY_SETTLE), cubes cut by
the image edge skipped, same-colour sightings merged. --truth also scores the map (found / missed / extra, error).
Run (WSL terminal 3; router, Isaac Sim playing with the arena from build_arena.py, landerpi_sim.launch.py running):
  source ~/hiwonder_msgs_ws/install/setup.bash
  cd /mnt/c/isaacsim/EC545/simulation/mission
  RUST_LOG=off python3 clear_lane_v3.py --dry        # one LOOK + the decision, NOTHING moves
  RUST_LOG=off python3 clear_lane_v3.py              # the mission (sim only)
Every state change is printed and logged to clear_lane_<time>.csv.
REAL ROBOT: refused unless --real is given. The wheels move: only when CJ says so, after the wheel tests.
"""
import argparse, csv, math, os, sys, threading, time

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
try:                                   # rclpy on the robot (Humble) may not have it: then the default handler
    from rclpy.signals import SignalHandlerOptions
except ImportError:  # pragma: no cover
    SignalHandlerOptions = None
from rclpy.time import Time
from geometry_msgs.msg import Twist
from sensor_msgs.msg import CameraInfo, Image, JointState
from nav_msgs.msg import Odometry
from servo_controller_msgs.msg import ServosPosition, ServoPosition
from tf2_ros import Buffer, TransformListener

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "real_demo", "robot_home", "perception"))
import survey_lidar as S   # noqa: E402
import park_table as P     # noqa: E402
import pick as PK          # noqa: E402
import gaze as G           # noqa: E402
from estimate import estimate                                      # noqa: E402
from estimate_all import estimate_all                              # noqa: E402  (v3 corridor mode: every cube)
from estimate_once import NS, img_to_np, quat_to_T, to_optical    # noqa: E402
from lane_detect import LANE_W_NOM, detect_lane, lane_lines_all, pick_cube, y_at               # noqa: E402

BOOT = [500, 730, 130, 100, 500]   # real robot home/boot pose (servos 1-5), also the sim default (set_home_pose.py)
GRIP_OPEN = 150
REAL_GRIP_OPEN = 201   # real LanderPi: the open stop is ~201; 150 (Hiwonder's boot value) pushes on it and heats (2026-11-16)
REAL_GRIP_CLOSE = 400  # real LanderPi: holds the 30 mm cube at 400 (gap ~12); 420 overshoots and heats (2026-11-16)
GRASP_X = 0.165      # m ahead of base_link: cube centre for the pick (turntable axis +0.0446 + reach 0.12 = real taught spot 16.4 cm)
BLIND_X = 0.42       # m, cube closer than this: the arm starts tracking it (boot-pose view ends at ~0.35 m)
STEP = 0.15          # m per FOLLOW step (choice)
APPROACH_STEP = 0.15 # m, max forward move per APPROACH step (choice)
V_MAX = 0.25         # m/s for go-to-pose moves (v2; v1 0.18, v0 0.12)
DROP_OUT = 0.045     # m, drop spot beyond the lane line's centre: tape half 0.012 + cube half 0.015 + 0.018 (choice)
TURN_X = 0.0446      # m, turntable axis ahead of base_link (gaze.AX); the drop spot goes beside it
HALF_W = 0.0867      # m, robot half width (fast_grab.py, measured footprint)
TAPE_HALF = 0.012    # m, half the blue tape width (build_arena.py choice)
LANE_MARGIN = 0.010  # m, kept between the robot's side and the tape (choice)
PARK_SEE = 0.80      # m, purple line closer than this -> park (it's visible from ~0.35-0.81 m in sim)
TARGET_IN = 0.20     # m, robot centre this far past the purple line = middle of the 40 cm target box
MAX_STEPS = 60       # LOOKs before giving up
MAX_TRAVEL = 4.0     # m of forward travel before giving up (lane 1.95 m + target)
SETTLE = 0.4         # s (sim) still before a look (was 0.6)
GRASP_TOL = 0.012    # m, cube this close to the grasp spot (seen by the camera) -> pick
TRACK_GATE = 0.08    # m, a detection of the same colour this close to the prediction = the tracked cube
LOST_MAX = 3         # looks in a row without the cube -> continue on the last estimate (odometry)
CLEAR_R = 0.07       # m, another cube closer than this to the drop spot -> move the drop spot further out
LINE_GATE = 0.08     # m, a seen blue line this close to the remembered lane line = the same line
AIM_SPEED = 400.0    # pulses/s for gaze moves (choice)
# continuous driving (CRUISE): the robot keeps moving and steers from every new frame
V_CRUISE = 0.28      # m/s forward along the lane (v2; v1 0.18) (choice)
V_SLOW = 0.12        # m/s, slowest forward speed when closing in on a cube (v2; v1 0.05) (choice)
SLOW_DIST = 0.20     # m, start slowing this far before the hand-over distance (v2; v1 0.30) (choice)
K_LAT, VY_MAX = 2.0, 0.15      # lateral gain (1/s) and limit (m/s) (v2; v1 1.5, 0.10) (choice)
K_HEAD, WZ_MAX = 1.5, 0.5      # heading gain (1/s) and limit (rad/s) (choice)
LOST_S = 2.0         # s (wall) without a good lane frame AND past LANE_MEMORY -> stop and LOOK (v2: was 1.0)
LANE_MEMORY = 0.40   # m: without a fresh lane frame, steer from the lane remembered in odometry for this far (v2)
V_MEMORY = 0.15      # m/s while steering from the remembered lane (v2)
CRUISE_MAX_S = 60.0  # s (wall) per cruise, safety
# concurrent approach / pick / carry (default): base and arm move at the same time
K_POS = 2.5          # 1/s, base position gain toward the goal pose (v2; v1 1.2) (choice)
V_TRACK = 0.25       # m/s, max base speed while closing in on the cube / carrying (v2; v1 0.14) (choice)
V_MIN_TRACK = 0.08   # m/s, slowest non-zero base speed: the real DC motors stall / jerk below this (v2; v1 0.02) (choice, measure)
AIM_EVERY = 0.25     # s (wall) between camera aims while moving
PRE_START = 0.08     # m from the pick spot: the arm leaves the camera aim and goes to the pre-grasp pose
SETTLE_TOL = 0.010   # m, base this close to its goal -> stop and grasp
PLACE_TOL = 0.015    # m, base this close to the lane-edge spot -> put the cube down (v2)
PRE_PLACE = 0.12     # m from the lane-edge spot: the arm goes to the place pose while the base finishes (v2)
CONTROL_HZ = 20.0    # wheel commands per second while the vision runs in its own thread (v2)
T_PUT, T_RELEASE = 0.45, 0.35   # s, put down + open (v2; v1 used pick.py place: swing 1.35 + 0.6 + 0.7 + 0.6 + home 0.9)
LIFT_CLEAR = 0.05    # m, after letting go the jaws rise STRAIGHT UP this far before the arm swings home: the jaw tips
                     # start ~8 mm below the cube's centre, so 0.05 m puts them ~2.7 cm above its top (v2, CJ 2026-11-19)
T_CLEAR = 0.35       # s for that vertical lift
TRACK_MAX_S = 90.0   # s (wall), safety
# v3 corridor mode (no lane tape)
CORRIDOR_W = 0.40    # m, width of the path to clear when there is no tape (CJ)
CUBE_HALF = 0.015    # m, a cube is debris if any part of it reaches into the corridor
DROP_OUT_CORR = 0.035  # m beyond the corridor edge for the drop spot: cube half 0.015 + 0.02 (choice)
NO_CUBE_DIST = 1.0   # m of driving with no cube seen in the corridor -> "no cubes left" (choice; camera sees ~0.8 m)
MAX_TRAVEL_CORR = 6.0  # m, safety
# v3 route choice (no tape): survey a fan, then clear the straight route with the FEWEST cubes
SURVEY_AIMS = [(0.7, b) for b in (-50, -25, 0, 25, 50)]   # (m, deg) floor points to look at: 5 looks, turntable
                     # +-50 deg (HFOV 71 -> view +-85 deg). Distance 0.7 only: gaze.py aims 1.1 m only ~15 pulses higher
                     # (same view, run 2026-11-19: 0 new cubes), and the 0.7 m view already reaches the 1.5 m cube range
SURVEY_SETTLE = 0.2  # s (sim) still before each survey look (SETTLE is 0.4) (choice)
ROUTE_HEADINGS = list(range(-30, 31, 10))   # deg relative to the start heading (build_arena.py uses the same set);
                                            # +-30: the far end of every crossing stays within the cube range (1.5 m)
CROSS_MARGIN = 0.30  # m, finish this far past the farthest cube mapped on the chosen route (the far side) (choice)
ROUTE_MIN_ALONG, ROUTE_LEN = 0.2, 1.6       # m, part of each route that is scored (the survey sees ~1.5 m)
CUBE_MERGE = 0.05    # m, two sightings of the SAME colour closer than this = the same cube (build_arena: >= 7 cm apart)
FLOOR_CUBE_Z = -0.039  # m, cube centre on the floor in base_link (sim: base_link 0.054 above the floor)


class Mission(S.Survey):
    def __init__(self):
        super().__init__()
        self.rgb = self.depth = self.cinfo = None
        self.multi = False            # v3 corridor mode: estimate_all (every cube) instead of estimate (one per colour)
        self.create_subscription(Image, NS + "/rgb0/image", lambda m: setattr(self, "rgb", m), 2)
        self.create_subscription(Image, NS + "/depth0/image_raw", lambda m: setattr(self, "depth", m), 2)
        self.create_subscription(CameraInfo, NS + "/depth0/camera_info", lambda m: setattr(self, "cinfo", m), 2)
        self.tfb = Buffer()
        self.tfl = TransformListener(self.tfb, self)
        self.js = {}
        self.create_subscription(JointState, "/controller_manager/joint_states", self.on_arm, 50)
        self.odom_hist = []         # (t, x, y, yaw), for the robot pose at a camera frame's time while moving
        self.cube_handoff = None    # (colour, cube odom xy, cube z) from CRUISE to the approach
        self.mode = None            # v3: "lane" (tape seen at the start) or "corridor" (no tape)
        self.goal_o = None          # v3: target marker position in odom, if one was seen
        self.lane_o = None          # (x, y, yaw, width): lane centre point + direction in odom, from the last good look
        self.create_subscription(Odometry, S.ODOM_TOPIC, self.on_odom_hist, 50)

    def on_odom_hist(self, m):
        q = m.pose.pose.orientation
        self.odom_hist.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x,
                               m.pose.pose.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))
        del self.odom_hist[:-400]

    def pose_at(self, t):
        """robot odom pose (x, y, yaw) at sim time t (interpolated); the latest pose if t is outside the history"""
        h = self.odom_hist
        if not h or t >= h[-1][0]:
            return (self.pos[0], self.pos[1], self.yaw)
        for i in range(len(h) - 1, 0, -1):
            if h[i - 1][0] <= t:
                (t0, x0, y0, a0), (t1, x1, y1, a1) = h[i - 1], h[i]
                k = (t - t0) / max(t1 - t0, 1e-9)
                return (x0 + k * (x1 - x0), y0 + k * (y1 - y0), a0 + k * S.wrap(a1 - a0))
        return h[0][1:]

    def send_nb(self, pulses=None, grip=None, dur=0.3):
        """servo command WITHOUT waiting (the base keeps moving meanwhile)"""
        m = ServosPosition(); m.duration = float(dur); m.position_unit = "pulse"
        if pulses:
            m.position = [ServoPosition(id=i + 1, position=float(v)) for i, v in enumerate(pulses)]
        if grip is not None:
            m.position.append(ServoPosition(id=10, position=float(grip)))
        self.servo.publish(m)

    def remember_lane(self, lane):
        """store the lane centre line in odom (only from looks that saw both lines)"""
        if self.mode == "corridor" or not lane.get("lane_ok") or lane.get("lane_width") is None or self.pos is None:
            return
        c = P.to_odom(self, (lane["x_ref"], lane["lane_offset"]))
        self.lane_o = (float(c[0]), float(c[1]), S.wrap(self.yaw + math.radians(lane["lane_heading_deg"])),
                       float(lane["lane_width"]))

    def on_arm(self, m):
        self.js.update(zip(m.name, m.position))

    def pulses(self):
        """current arm servos 1-5 in pulses (same conversion as the sim bridge / Hiwonder: 500 + rad / rad-per-pulse)"""
        if not all("joint%d" % i in self.js for i in range(1, 6)):
            return list(BOOT)
        return [500 + self.js["joint%d" % i] / S.RAD_PER_PULSE for i in range(1, 6)]

    def aim(self, point_R):
        """Point the wrist camera at point_R (base_link x, y, z) with gaze.py; keeps the gripper as it is."""
        cur = self.pulses()
        Pp = G.gaze_pose(list(point_R), cur)
        if Pp is None:
            return False
        dur = 0.3 + max(abs(a - b) for a, b in zip(Pp, cur)) / AIM_SPEED
        PK.Picker(self).send(Pp, None, dur)
        return True

    def stop(self):
        for _ in range(3):
            try:
                self.cmd.publish(Twist())
            except Exception as e:  # noqa: BLE001
                print("could not send the stop command:", e); return
            time.sleep(0.03)

    def boot_pose(self, dur=1.2):
        PK.Picker(self).send(BOOT, GRIP_OPEN, dur)

    def frame(self, newer_than=None, timeout=10.0, stop_first=True):
        """(rgb msg, depth msg) with stamps within 0.1 s of each other and newer than newer_than (sim time)."""
        if stop_first:
            self.stop(); self.wait(SETTLE)
            newer_than = self.now()
            self.rgb = self.depth = None
        ts = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9  # noqa: E731
        tol = 0.05 if stop_first else 0.0                 # moving: strictly newer frames only
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            r, d = self.rgb, self.depth
            if r is not None and d is not None and self.cinfo is not None and abs(ts(r) - ts(d)) <= 0.1 and \
                    (newer_than is None or (ts(r) > newer_than - tol and ts(d) > newer_than - tol)):
                return r, d, ts(d)
            time.sleep(0.02)
        return None

    def process(self, r, d):
        """lane + cubes from one frame pair; None if no TF yet. The camera pose is taken at the frame's own time
        (the arm may be moving), else the latest."""
        try:
            try:
                tr = self.tfb.lookup_transform("base_footprint", d.header.frame_id, Time.from_msg(d.header.stamp))
            except Exception:  # noqa: BLE001
                tr = self.tfb.lookup_transform("base_footprint", d.header.frame_id, Time())
            to = self.tfb.lookup_transform("base_link", "base_footprint", Time())
        except Exception:  # noqa: BLE001
            return None
        T, _ = to_optical(quat_to_T(tr.transform.translation, tr.transform.rotation))
        T_out = quat_to_T(to.transform.translation, to.transform.rotation)
        K = np.array(self.cinfo.k, float).reshape(3, 3)
        rgb, dep = img_to_np(r), img_to_np(d)
        lane = detect_lane(rgb, dep, K, T, d.encoding)
        est = estimate_all if self.multi else estimate
        cubes = est(rgb, dep, K, T, d.encoding, colors=["red", "green", "blue"], T_out_base=T_out,
                    out_frame="base_link")
        return lane, cubes, T_out

    def look(self):
        """Stop, wait SETTLE, one fresh frame -> (lane, cubes in base_link, T_out). None if no frame / TF."""
        t0 = time.monotonic()
        while time.monotonic() - t0 < 10.0:
            f = self.frame()
            if f is None:
                return None
            res = self.process(f[0], f[1])
            if res is not None:
                self.remember_lane(res[0])
                return res
        return None


class Vision(threading.Thread):
    """v2: processes the newest camera frame in the background; latest = (stamp, pose at that time, (lane, cubes, T_out))"""
    def __init__(self, n):
        super().__init__(daemon=True)
        self.n, self.latest, self.on, self._last = n, None, False, None

    def run(self):
        while True:
            if not self.on:
                time.sleep(0.02)
                continue
            f = self.n.frame(newer_than=self._last, timeout=0.2, stop_first=False)
            if f is None or (self._last is not None and f[2] <= self._last):
                continue
            self._last = f[2]
            try:
                res = self.n.process(f[0], f[1])
            except Exception as e:  # noqa: BLE001
                print("vision thread:", e)
                continue
            if res is not None:
                self.latest = (f[2], self.n.pose_at(f[2]), res)

    def start_new(self):
        self.latest, self.on = None, True

    def stop_new(self):
        self.on = False


def goal_for(n, target_robot, at_robot, dyaw=0.0):
    """Odom goal pose that brings a point now at target_robot (robot frame) to at_robot, turning by dyaw."""
    p_o = P.to_odom(n, target_robot)
    yaw = S.wrap(n.yaw + dyaw)
    c, s = math.cos(yaw), math.sin(yaw)
    return p_o[0] - (c * at_robot[0] - s * at_robot[1]), p_o[1] - (s * at_robot[0] + c * at_robot[1]), yaw


def lane_limit(n):
    """largest allowed |offset| of the robot centre from the lane centre so the body stays inside the lane"""
    w = n.lane_o[3] if n.lane_o else LANE_W_NOM
    return max(0.0, w / 2 - TAPE_HALF - HALF_W - LANE_MARGIN)


def lane_coords(n, x, y):
    """odom point -> (along, lateral) in the remembered lane frame"""
    cx, cy, cyaw, _ = n.lane_o
    c, s = math.cos(cyaw), math.sin(cyaw)
    dx, dy = x - cx, y - cy
    return c * dx + s * dy, -s * dx + c * dy


def clamp(n, gx, gy, gyaw):
    """keep a goal pose inside the lane band, parallel to the lane. Returns (gx, gy, gyaw, clamped?)"""
    if n.lane_o is None:
        return gx, gy, gyaw, False
    cx, cy, cyaw, _ = n.lane_o
    a, lat = lane_coords(n, gx, gy)
    lim = lane_limit(n)
    lat2 = max(-lim, min(lim, lat))
    c, s = math.cos(cyaw), math.sin(cyaw)
    return cx + c * a - s * lat2, cy + s * a + c * lat2, cyaw, abs(lat2 - lat) > 1e-4


def gap(n, gx, gy, gyaw):
    """distance from the robot to the CLAMPED goal (nothing moves). Returns (distance, clamped?)"""
    gx, gy, _, clamped = clamp(n, gx, gy, gyaw)
    return math.hypot(gx - n.pos[0], gy - n.pos[1]), clamped


def lane_to_odom(n, a, lat):
    cx, cy, cyaw, _ = n.lane_o
    c, s = math.cos(cyaw), math.sin(cyaw)
    return cx + c * a - s * lat, cy + s * a + c * lat


def drive(n, gx, gy, gyaw, max_step=None, slow=False):
    """clamped go-to-pose, at most max_step metres of travel. Returns the distance still left to the clamped goal."""
    gx, gy, gyaw, clamped = clamp(n, gx, gy, gyaw)
    dx, dy = gx - n.pos[0], gy - n.pos[1]
    dist = math.hypot(dx, dy)
    if max_step is not None and dist > max_step:
        k = max_step / dist
        sx, sy = n.pos[0] + dx * k, n.pos[1] + dy * k
    else:
        sx, sy = gx, gy
    P.drive_to(n, sx, sy, gyaw, v_max=V_MAX * (0.6 if slow else 1.0), timeout=40)
    return math.hypot(gx - n.pos[0], gy - n.pos[1]), clamped


def match(cubes, color, pred_R):
    """the detection of this colour nearest the predicted position (base_link xy), within TRACK_GATE"""
    best = None
    for c in cubes:
        d = math.hypot(c["pos"][0] - pred_R[0], c["pos"][1] - pred_R[1])
        if c["color"] == color and d < TRACK_GATE and (best is None or d < best[0]):
            best = (d, c)
    return best[1] if best else None


def side_line_now(n, sgn):
    """the lane line on side sgn (+1 left, -1 right) as (point, direction) in odom, from the remembered lane"""
    cx, cy, cyaw, w = n.lane_o
    c, s = math.cos(cyaw), math.sin(cyaw)
    return (cx - s * sgn * w / 2, cy + c * sgn * w / 2), (c, s)


def drop_spot(n, sgn, others_o):
    """drop spot in odom: just outside the side line, beside the turntable at the robot's position along the lane,
    moved along the lane until it is CLEAR_R from every cube already seen out there"""
    cx, cy, cyaw, w = n.lane_o
    c, s = math.cos(cyaw), math.sin(cyaw)
    turn_o = P.to_odom(n, (TURN_X, 0.0))
    a0, _ = lane_coords(n, *turn_o)
    lat = sgn * (w / 2 + DROP_OUT)
    for k in (0, 1, -1, 2, -2, 3, -3):
        a = a0 + k * CLEAR_R
        x, y = cx + c * a - s * lat, cy + s * a + c * lat
        if all(math.hypot(x - ox, y - oy) >= CLEAR_R for ox, oy in others_o):
            return (x, y), k != 0
    return (cx + c * a0 - s * lat, cy + s * a0 + c * lat), False


def to_odom_at(pose, p):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([x + c * p[0] - s * p[1], y + s * p[0] + c * p[1]])


def vel_toward(n, gx, gy, gyaw, vmax=None):
    """one velocity command toward a CLAMPED goal pose (body stays in the lane). Returns the remaining distance."""
    vmax = V_TRACK if vmax is None else vmax           # read at call time (--speed scales it)
    gx, gy, gyaw, _ = clamp(n, gx, gy, gyaw)
    dx, dy = gx - n.pos[0], gy - n.pos[1]
    c, s = math.cos(n.yaw), math.sin(n.yaw)
    bx, by = c * dx + s * dy, -s * dx + c * dy
    err = math.hypot(bx, by)
    v = max(V_MIN_TRACK, min(vmax, K_POS * err)) if err > SETTLE_TOL else 0.0
    t = Twist()
    if err > 1e-6:
        t.linear.x, t.linear.y = v * bx / err, v * by / err
    t.angular.z = max(-WZ_MAX, min(WZ_MAX, K_HEAD * S.wrap(gyaw - n.yaw)))
    n.cmd.publish(t)
    return err


JOINT5_AXIS = np.array([-0.000183, 0.0, -1.0])   # URDF joint5 axis (link5 frame); the jaws close along guide_rod_link y


def jaw_state(n):
    """(closing-direction yaw in base_link [deg], sign of the wrist axis' z) from TF; None if TF is missing"""
    try:
        g = n.tfb.lookup_transform("base_link", "guide_rod_link", Time())
        l5 = n.tfb.lookup_transform("base_link", "link5", Time())
    except Exception:  # noqa: BLE001
        return None
    Rg = quat_to_T(g.transform.translation, g.transform.rotation)[:3, :3]
    R5 = quat_to_T(l5.transform.translation, l5.transform.rotation)[:3, :3]
    yax = Rg[:, 1]
    return math.degrees(math.atan2(yax[1], yax[0])), (1.0 if (R5 @ JOINT5_AXIS)[2] > 0 else -1.0)


def wrist_for_faces(n, cube_yaw_R):
    """servo-5 pulse that turns the jaws so they close on two opposite FACES of the cube (not its corners).
    cube_yaw_R: a side direction of the cube in base_link (deg, any of the 4). Returns (pulse, turn_deg) or None."""
    js = jaw_state(n)
    if js is None or "joint5" not in n.js or cube_yaw_R is None:
        return None
    alpha, sgn = js
    d = (cube_yaw_R - alpha) % 90.0                      # a cube looks the same every 90 deg
    if d > 45.0:
        d -= 90.0                                        # smallest turn, -45..+45 deg
    q5 = n.js["joint5"] + sgn * math.radians(d)         # axis up: +q turns the jaws counter-clockwise (seen from above)
    return max(0.0, min(1000.0, 500 + q5 / S.RAD_PER_PULSE)), d


def pick_goal(n, cube_o):
    """odom goal pose that puts the cube at the grasp spot (clamped to the lane later), parallel to the lane"""
    yaw = n.lane_o[2] if n.lane_o else n.yaw
    c, s = math.cos(yaw), math.sin(yaw)
    return cube_o[0] - c * GRASP_X, cube_o[1] - s * GRASP_X, yaw


def _fake(pose):
    return type("Pose", (), {"pos": pose[:2], "yaw": pose[2]})()


def track_pick(n, picker, color, cube_o, cz, mark):
    """v2: base drives to the pick spot at CONTROL_HZ while the vision thread re-measures the cube and the arm keeps
    the camera on it; PRE_START from the spot the arm goes to pre-grasp; grasp, wrist turned to the faces, close,
    lift without waiting. Returns (ok, cz)."""
    V, dt = n.vision, 1.0 / CONTROL_HZ
    t0, t_aim, seen_stamp, phase, seen_n, cube_yaw_o = time.monotonic(), 0.0, None, "track", 0, None
    V.start_new()
    try:
        while time.monotonic() - t0 < TRACK_MAX_S:
            L = V.latest
            if L is not None and L[0] != seen_stamp:
                seen_stamp, pose_f, res = L
                c = match(res[1], color, P.to_robot(_fake(pose_f), cube_o))
                if c is not None:
                    cube_o, cz, seen_n = to_odom_at(pose_f, c["pos"][:2]), c["pos"][2], seen_n + 1
                    if c.get("heading_out_deg") is not None:
                        cube_yaw_o = c["heading_out_deg"] + math.degrees(pose_f[2])
            gx, gy, gyaw = pick_goal(n, cube_o)
            err = vel_toward(n, gx, gy, gyaw)
            cube_R = P.to_robot(n, cube_o)
            if phase == "track":
                if time.monotonic() - t_aim > AIM_EVERY:
                    t_aim = time.monotonic()
                    Pp = G.gaze_pose([cube_R[0], cube_R[1], cz], n.pulses())
                    if Pp is not None:
                        n.send_nb(Pp, None, AIM_EVERY)
                if err < PRE_START:
                    gxc, gyc, _, _ = clamp(n, gx, gy, gyaw)
                    end_R = P.to_robot(_fake((gxc, gyc, gyaw)), cube_o)
                    ax = [end_R[0] - G.AX, end_R[1], cz + G.ZOFF]
                    p_pre = picker.ik([ax[0], ax[1], ax[2] - PK.GRASP_BELOW + PK.PRE_UP])
                    if p_pre is not None:
                        n.send_nb(p_pre, PK.GRIP_OPEN, PK.T_PRE)
                    t_pre = n.now()
                    phase = "pre"
                    mark("APPROACH", "%s cube %.3f m away (seen %d times while driving): arm to pre-grasp" % (
                        color, err, seen_n))
            elif err < SETTLE_TOL:
                break
            time.sleep(dt)
        V.stop_new()
        n.stop()
        cube_R = P.to_robot(n, cube_o)
        mark("PICK", "%s cube at (%.3f, %+.3f) base_link, z %.3f" % (color, cube_R[0], cube_R[1], cz))
        ax = [cube_R[0] - G.AX, cube_R[1], cz + G.ZOFF]
        grasp = [ax[0], ax[1], ax[2] - PK.GRASP_BELOW]
        p_pre, p_grasp = picker.ik([grasp[0], grasp[1], grasp[2] + PK.PRE_UP]), picker.ik(grasp)
        if p_pre is None or p_grasp is None:
            return False, cz
        if phase == "pre":                                    # let the arm finish its move to pre-grasp
            n.wait(max(0.0, PK.T_PRE - (n.now() - t_pre)))
        picker.send(p_pre, PK.GRIP_OPEN, 0.3)
        w = wrist_for_faces(n, None if cube_yaw_o is None else cube_yaw_o - math.degrees(n.yaw))
        if w is not None:
            p_pre, p_grasp = list(p_pre), list(p_grasp)
            p_pre[4] = p_grasp[4] = w[0]
            picker.send(p_pre, None, 0.25 + abs(w[1]) / 180.0)
            mark("PICK", "wrist turned %+.0f deg to grip the faces (servo 5 -> %.0f)" % (w[1], w[0]))
        else:
            mark("PICK", "wrist not turned (no cube heading or no TF)")
        picker.send(p_grasp, None, PK.T_DOWN)
        picker.send(None, PK.GRIP_CLOSE, PK.T_CLOSE)
        n.send_nb(p_pre, None, PK.T_LIFT)                     # lift while the base starts toward the lane edge
        return True, cz
    finally:
        V.stop_new()
        n.stop()


def carry_place(n, picker, color, cz, placed_o, mark):
    """v2: right after the lift the base heads for the nearer lane edge (inside the lane) at CONTROL_HZ while the
    camera watches the drop spot; PRE_PLACE from the edge the arm goes to the place pose; on arrival straight down,
    open. Returns (ok, drop_o, drop_R)."""
    V, dt = n.vision, 1.0 / CONTROL_HZ
    pos_r = lane_coords(n, *n.pos)[1]
    sgn = 1.0 if pos_r >= 0 else -1.0
    side = "left" if sgn > 0 else "right"
    along, _ = lane_coords(n, *n.pos)
    gx, gy = lane_to_odom(n, along, sgn * lane_limit(n))
    gyaw = n.lane_o[2]
    gxc, gyc, _, _ = clamp(n, gx, gy, gyaw)
    end = _fake((gxc, gyc, gyaw))
    drop_o, _ = drop_spot(n, sgn, placed_o)
    mark("PLACE", "carrying the %s cube to the %s line (nearer, robot %+.3f m off centre)" % (color, side, pos_r))
    t0, t_aim, seen_stamp, phase, line_note = time.monotonic(), 0.0, None, "watch", ""
    V.start_new()
    try:
        while time.monotonic() - t0 < TRACK_MAX_S:
            err = vel_toward(n, gx, gy, gyaw)
            L = V.latest
            if phase == "watch" and L is not None and L[0] != seen_stamp:
                seen_stamp, pose_f, res = L
                fake = _fake(pose_f)
                d_f = P.to_robot(fake, drop_o)
                pt, dr = side_line_now(n, sgn)
                la, lb = P.to_robot(fake, pt), P.to_robot(fake, (pt[0] + 0.3 * dr[0], pt[1] + 0.3 * dr[1]))
                pred_y = la[1] + (d_f[0] - la[0]) * (lb[1] - la[1]) / max(1e-6, lb[0] - la[0])
                best = None
                for ln in lane_lines_all(res[0]):
                    y = y_at(ln, d_f[0])
                    if abs(y - pred_y) < LINE_GATE and (best is None or abs(y - pred_y) < abs(best - pred_y)):
                        best = y
                if best is not None:
                    drop_o = to_odom_at(pose_f, (d_f[0], best + sgn * DROP_OUT))
                    line_note = " | %s line seen at %+.3f m" % (side, best)
                for c in res[1]:
                    if c["pos"][2] <= cz + 0.02:
                        o = to_odom_at(pose_f, c["pos"][:2])
                        if math.hypot(o[0] - drop_o[0], o[1] - drop_o[1]) < CLEAR_R:
                            placed_o.append((float(o[0]), float(o[1])))
                            drop_o, _ = drop_spot(n, sgn, placed_o)
                            line_note += " | %s cube at the spot: moved along" % c["color"]
            if phase == "watch":
                if time.monotonic() - t_aim > AIM_EVERY:
                    t_aim = time.monotonic()
                    d_R = P.to_robot(n, drop_o)
                    Pp = G.gaze_pose([d_R[0], d_R[1], cz], n.pulses())
                    if Pp is not None:
                        n.send_nb(Pp, None, AIM_EVERY)
                if err < PRE_PLACE:                          # arm to the place pose for where the base will stop
                    d_end = P.to_robot(end, drop_o)
                    tip = [d_end[0] - G.AX, d_end[1], cz + G.ZOFF - PK.GRASP_BELOW + PK.RELEASE_ABOVE]
                    p_pre = picker.ik([tip[0], tip[1], tip[2] + PK.PRE_UP], PK.PITCH, PK.PITCH_RANGE)
                    if p_pre is not None:
                        n.send_nb(p_pre, None, 0.8)
                    t_pre = n.now()
                    phase = "pre"
                    mark("PLACE", "%.3f m to the lane edge: arm to the place pose%s" % (err, line_note))
            elif err < PLACE_TOL:
                break
            time.sleep(dt)
        V.stop_new()
        n.stop()
        drop_R = P.to_robot(n, drop_o)
        for out in (DROP_OUT, 0.035, 0.030):                 # straight down from where the arm already is
            R2 = np.array([drop_R[0], drop_R[1] - sgn * (DROP_OUT - out)])
            tip = [R2[0] - G.AX, R2[1], cz + G.ZOFF - PK.GRASP_BELOW + PK.RELEASE_ABOVE]
            p_put = picker.ik(tip, PK.PITCH, PK.PITCH_RANGE)
            if p_put is not None:
                if phase == "pre":                            # the arm must be in the place pose before going down
                    n.wait(max(0.0, 0.8 - (n.now() - t_pre)))
                picker.send(p_put, None, T_PUT)
                picker.send(None, PK.GRIP_OPEN, T_RELEASE)
                p_up = picker.ik([tip[0], tip[1], tip[2] + LIFT_CLEAR], PK.PITCH, PK.PITCH_RANGE) or \
                    picker.ik([tip[0], tip[1], tip[2] + PK.PRE_UP], PK.PITCH, PK.PITCH_RANGE)
                if p_up is not None:                          # straight up, clear of the cube, THEN home (caller)
                    picker.send(p_up, None, T_CLEAR)
                else:
                    mark("PLACE", "no IK for the vertical lift - going home from the cube (check for a bump)")
                mark("PLACE", "put down at (%.3f, %+.3f), %.3f m beyond the line, jaws lifted clear%s" % (
                    R2[0], R2[1], out, line_note))
                return True, P.to_odom(n, R2), R2
            mark("PLACE", "no IK at %.3f m beyond the line: trying closer" % out)
        return False, drop_o, drop_R
    finally:
        V.stop_new()
        n.stop()


def cruise(n, mark, start):
    """v2 CRUISE: wheels commanded at CONTROL_HZ from the newest processed frame (vision thread); heads for the
    nearest in-lane cube, slows near it (never below V_SLOW); returns ('cube'|'target'|'lost'|'travel'|'timeout', note)."""
    V, dt = n.vision, 1.0 / CONTROL_HZ
    last_ok, seen_stamp, last_note, t0, cmd = time.monotonic(), None, 0.0, time.monotonic(), Twist()
    mem_start = tuple(n.pos)                                  # where the robot last had a fresh lane frame
    V.start_new()
    try:
        while time.monotonic() - t0 < CRUISE_MAX_S:
            if np.linalg.norm(np.array(n.pos) - start) > MAX_TRAVEL:
                return "travel", "travelled more than %.1f m" % MAX_TRAVEL
            L = V.latest
            if L is not None and L[0] != seen_stamp:
                seen_stamp, pose_f, (lane, cubes, T_out) = L
                if lane.get("lane_ok") and lane.get("lane_width") is not None:
                    last_ok = time.monotonic()
                    n.remember_lane(lane)
                    target, _ = pick_cube(lane, cubes, T_out)
                    off, head = lane["lane_offset"], math.radians(lane["lane_heading_deg"])
                    lim, tx = lane_limit(n), lane.get("target_x")
                    if target is not None and target["pos"][0] <= BLIND_X + 0.03:
                        n.cube_handoff = (target["color"], to_odom_at(pose_f, target["pos"][:2]), target["pos"][2])
                        return "cube", "%s cube at %.2f m" % (target["color"], target["pos"][0])
                    if tx is not None and tx < PARK_SEE and target is None:
                        return "target", "purple line %.2f m ahead" % tx
                    if target is not None:
                        cx, cy = target["pos"][0], target["pos"][1]
                        desired = max(-lim, min(lim, cy - off))
                        vx = max(V_SLOW, min(V_CRUISE, V_CRUISE * (cx - BLIND_X) / SLOW_DIST))
                    else:
                        desired, vx = 0.0, V_CRUISE
                    ey = desired + off
                    cmd = Twist()
                    cmd.linear.x = vx
                    cmd.linear.y = max(-VY_MAX, min(VY_MAX, K_LAT * ey))
                    cmd.angular.z = max(-WZ_MAX, min(WZ_MAX, K_HEAD * head))
                    if time.monotonic() - last_note > 2.0:
                        last_note = time.monotonic()
                        mark("CRUISE", "vx %.2f vy %+.2f wz %+.2f | lane offset %+.3f heading %+.1f | %s" % (
                            cmd.linear.x, cmd.linear.y, cmd.angular.z, off, math.degrees(head),
                            ("%s cube at %.2f m" % (target["color"], target["pos"][0])) if target else "no cube in the lane"))
            if seen_stamp is None or time.monotonic() - last_ok > 0.5:    # no fresh lane: the remembered one
                if n.lane_o is None or np.linalg.norm(np.array(n.pos) - np.array(mem_start)) > LANE_MEMORY:
                    if time.monotonic() - last_ok > LOST_S:
                        return "lost", "no good lane frame for %.1f s and %.2f m on memory" % (LOST_S, LANE_MEMORY)
                    cmd = Twist()                                # stop, wait for the camera
                else:
                    lat = lane_coords(n, *n.pos)[1]
                    cmd = Twist()
                    cmd.linear.x = V_MEMORY
                    cmd.linear.y = max(-VY_MAX, min(VY_MAX, K_LAT * (-lat)))
                    cmd.angular.z = max(-WZ_MAX, min(WZ_MAX, K_HEAD * S.wrap(n.lane_o[2] - n.yaw)))
            else:
                mem_start = tuple(n.pos)
            n.cmd.publish(cmd)                                # keep the wheels fed at CONTROL_HZ
            time.sleep(dt)
        return "timeout", "cruise longer than %.0f s" % CRUISE_MAX_S
    finally:
        V.stop_new()
        n.stop()


# ---------------- v3: corridor mode (no lane tape) ----------------
def corridor_debris(n, cubes, pose_f):
    """cubes that intrude into the corridor ahead of the robot (any part inside CORRIDOR_W), nearest first.
    Marks every cube with in_lane / pos_fp for the log. Returns (nearest cube or None, its odom xy)."""
    best = None
    a_robot = lane_coords(n, *pose_f[:2])[0]
    for c in cubes:
        o = to_odom_at(pose_f, c["pos"][:2])
        a, lat = lane_coords(n, *o)
        c["pos_fp"] = np.array(c["pos"][:2])
        c["in_lane"] = bool(abs(lat) < CORRIDOR_W / 2 + CUBE_HALF and a > a_robot - 0.05 and c["pos"][2] < 0.0)
        if c["in_lane"] and (best is None or a < best[0]):
            best = (a, c, o)
    return (best[1], best[2]) if best else (None, None)


def cruise_corridor(n, mark, start):
    """v3 CRUISE without tape: drive straight along the corridor (start heading, CORRIDOR_W wide), steering from
    odometry; the camera (vision thread) looks for cubes in the corridor and for a target marker.
    Returns ('cube' | 'clear' | 'lost' | 'travel' | 'timeout', note)."""
    V, dt = n.vision, 1.0 / CONTROL_HZ
    seen_stamp, last_frame, last_note, t0 = None, time.monotonic(), 0.0, time.monotonic()
    last_cube_at, near = tuple(n.pos), None
    V.start_new()
    try:
        while time.monotonic() - t0 < CRUISE_MAX_S:
            if np.linalg.norm(np.array(n.pos) - start) > MAX_TRAVEL_CORR:
                return "travel", "travelled more than %.1f m" % MAX_TRAVEL_CORR
            L = V.latest
            if L is not None and L[0] != seen_stamp:
                seen_stamp, pose_f, (lane, cubes, T_out) = L
                last_frame = time.monotonic()
                c, o = corridor_debris(n, cubes, pose_f)
                near = None
                if c is not None:
                    last_cube_at = tuple(n.pos)
                    near = c
                    if c["pos"][0] <= BLIND_X + 0.03:
                        n.cube_handoff = (c["color"], o, c["pos"][2])
                        return "cube", "%s cube at %.2f m in the corridor" % (c["color"], c["pos"][0])
                tx = lane.get("target_x")
                if tx is not None and n.goal_o is None:          # a target marker (purple crossing line, for now)
                    n.goal_o = tuple(to_odom_at(pose_f, (tx + TARGET_IN, 0.0)))
                    mark("CRUISE", "target marker seen %.2f m ahead: will finish there" % tx)
            if time.monotonic() - last_frame > LOST_S:
                return "lost", "no camera frame for %.1f s" % LOST_S
            if np.linalg.norm(np.array(n.pos) - np.array(last_cube_at)) >= NO_CUBE_DIST:
                return "clear", "no cube in the corridor for the last %.1f m" % NO_CUBE_DIST
            lat = lane_coords(n, *n.pos)[1]
            vx = V_CRUISE
            if near is not None:
                vx = max(V_SLOW, min(V_CRUISE, V_CRUISE * (near["pos"][0] - BLIND_X) / SLOW_DIST))
            cmd = Twist()
            cmd.linear.x = vx
            cmd.linear.y = max(-VY_MAX, min(VY_MAX, K_LAT * (-lat)))
            cmd.angular.z = max(-WZ_MAX, min(WZ_MAX, K_HEAD * S.wrap(n.lane_o[2] - n.yaw)))
            n.cmd.publish(cmd)
            if time.monotonic() - last_note > 2.0:
                last_note = time.monotonic()
                mark("CRUISE", "vx %.2f vy %+.2f | corridor offset %+.3f | %s" % (
                    cmd.linear.x, cmd.linear.y, lat, ("%s cube at %.2f m" % (near["color"], near["pos"][0]))
                    if near is not None else "no cube in the corridor"))
            time.sleep(dt)
        return "timeout", "cruise longer than %.0f s" % CRUISE_MAX_S
    finally:
        V.stop_new()
        n.stop()


def survey(n, mark):
    """v3 corridor mode: stand still, aim the arm camera at a fan of floor points (SURVEY_AIMS) and map every cube
    seen into odometry (estimate_all: all cubes per frame; cubes cut by the image edge skipped; same-colour sightings
    within CUBE_MERGE merged). Returns a list of odom (x, y, colour)."""
    global SETTLE
    found = []                                          # [x, y, hits, colour]
    old_settle, SETTLE = SETTLE, SURVEY_SETTLE
    t0 = n.now()
    try:
        for d, b in SURVEY_AIMS:
            br = math.radians(b)
            n.aim((TURN_X + d * math.cos(br), d * math.sin(br), FLOOR_CUBE_Z))
            f = n.frame()                               # stop + settle + fresh frame
            res = n.process(f[0], f[1]) if f is not None else None
            if res is None:
                continue
            pose_f = n.pose_at(f[2])
            k_new = 0
            for c in res[1]:
                if c["pos"][2] >= 0.0 or c.get("at_border"):   # only whole cubes on the floor
                    continue
                o = to_odom_at(pose_f, c["pos"][:2])
                for q in found:
                    if q[3] == c["color"] and math.hypot(q[0] - o[0], q[1] - o[1]) < CUBE_MERGE:
                        q[0], q[1], q[2] = (q[0] * q[2] + o[0]) / (q[2] + 1), (q[1] * q[2] + o[1]) / (q[2] + 1), q[2] + 1
                        break
                else:
                    found.append([float(o[0]), float(o[1]), 1, c["color"]])
                    k_new += 1
            mark("SURVEY", "look at %.1f m %+d deg: %d cubes in view, %d new (%d mapped)" % (
                d, b, len(res[1]), k_new, len(found)))
    finally:
        SETTLE = old_settle
    mark("SURVEY", "%d looks, %d cubes mapped, %.1f s (sim)" % (len(SURVEY_AIMS), len(found), n.now() - t0))
    return [(q[0], q[1], q[3]) for q in found]


def route_counts(cubes_o, start_pose):
    """cubes reaching into each straight CORRIDOR_W route from the start (ROUTE_HEADINGS, relative to the start
    heading), counted from ROUTE_MIN_ALONG to ROUTE_LEN ahead"""
    x0, y0, yaw0 = start_pose
    out = {}
    for h in ROUTE_HEADINGS:
        yaw = yaw0 + math.radians(h)
        c, s = math.cos(yaw), math.sin(yaw)
        k = 0
        for (x, y, *_) in cubes_o:
            a, lat = c * (x - x0) + s * (y - y0), -s * (x - x0) + c * (y - y0)
            if ROUTE_MIN_ALONG < a < ROUTE_LEN and abs(lat) < CORRIDOR_W / 2 + CUBE_HALF:
                k += 1
        out[h] = k
    return out


def choose_route(counts):
    """fewest cubes; ties -> the smallest turn"""
    return min(counts, key=lambda h: (counts[h], abs(h)))


def run_corridor(n, picker, mark, start, start_pose, placed_o=None, far_along=0.0):
    """v3: no lane tape. Clear a CORRIDOR_W path straight ahead until no cube is in it, then go to the target
    marker if one was seen, else to the far side: at least CROSS_MARGIN past far_along (the farthest cube mapped
    on the route, m from the start along it). Body kept inside the corridor."""
    cleared, rounds = 0, 0
    placed_o = list(placed_o or [])                   # cubes known to be outside the route: drop spots avoid them
    while rounds < MAX_STEPS:
        rounds += 1
        why, note = cruise_corridor(n, mark, start)
        mark("CRUISE", "stopped: %s (%s)" % (why, note))
        if why == "cube":
            color, cube_o, cz = n.cube_handoff
            if not handle_cube(n, picker, color, cube_o, cz, placed_o, mark):
                return
            cleared += 1
            mark("PLACE", "%d cube(s) cleared - straight on to the next one" % cleared)
            continue
        if why == "travel":
            mark("ABORT", note); return
        if why in ("lost", "timeout"):
            if n.look() is None:
                mark("ABORT", "no camera frame + TF"); return
            continue
        break                                                # 'clear'
    n.send_nb(BOOT, GRIP_OPEN, 1.0)
    if n.goal_o is not None:
        mark("GOAL", "corridor clear (%d cube(s)): driving to the target marker" % cleared)
        drive(n, n.goal_o[0], n.goal_o[1], n.lane_o[2])
        mark("DONE", "at the target, %d cube(s) cleared" % cleared)
    else:
        along, _ = lane_coords(n, *n.pos)
        goal_a = far_along + CROSS_MARGIN
        if along < goal_a:
            gx, gy = lane_to_odom(n, goal_a, 0.0)
            mark("GOAL", "route clear (%d cube(s)): on to the far side, %.2f m along the route" % (cleared, goal_a))
            drive(n, gx, gy, n.lane_o[2])
            along, _ = lane_coords(n, *n.pos)
        mark("DONE", "on the far side, %.2f m along the route (farthest mapped cube %.2f m), %d cube(s) cleared" % (
            along, far_along, cleared))


def handle_cube(n, picker, color, cube_o, cz, placed_o, mark):
    """approach + pick + carry + place, base and arm together. Arm back to the boot pose while the mission goes on."""
    mark("APPROACH", "%s cube: driving to it while the arm tracks it" % color)
    ok, cz = track_pick(n, picker, color, cube_o, cz, mark)
    if not ok:
        mark("ABORT", "no IK solution for the pick"); return False
    ok, drop_o, drop_R = carry_place(n, picker, color, cz, placed_o, mark)
    if not ok:
        mark("ABORT", "no IK solution for the place - cube still held"); return False
    placed_o.append((float(drop_o[0]), float(drop_o[1])))
    mark("PLACE", "placed at (%.3f, %+.3f)" % (drop_R[0], drop_R[1]))
    n.send_nb(BOOT, GRIP_OPEN, 1.0)                           # arm home WHILE the next look / cruise starts
    return True


def main():
    global GRIP_OPEN
    ap = argparse.ArgumentParser(description="EC545 clear-the-lane mission (sim first)")
    ap.add_argument("--steps", action="store_true", help="old step-and-look FOLLOW instead of continuous CRUISE")
    ap.add_argument("--dry", action="store_true", help="one LOOK and the decision; nothing moves")
    ap.add_argument("--real", action="store_true", help="real robot (wall clock). Wheels move: only when CJ says so")
    ap.add_argument("--truth", help="arena_truth.json (sim): check the route choice against the hidden cheapest route")
    ap.add_argument("--speed", type=float, default=1.0, help="scale every base speed (0.3-1.0), e.g. 0.5 for a first real run")
    a = ap.parse_args()
    global V_MAX, V_CRUISE, V_SLOW, V_TRACK, V_MEMORY, VY_MAX, WZ_MAX
    k = max(0.3, min(1.0, a.speed))
    if k < 1.0:                                       # never below the motors' useful minimum V_MIN_TRACK
        V_MAX, V_CRUISE, V_TRACK, VY_MAX, WZ_MAX = V_MAX * k, V_CRUISE * k, V_TRACK * k, VY_MAX * k, WZ_MAX * k
        V_SLOW, V_MEMORY = max(V_MIN_TRACK, V_SLOW * k), max(V_MIN_TRACK, V_MEMORY * k)
        print("speed x%.2f: cruise %.2f, approach/carry %.2f, go-to %.2f m/s" % (k, V_CRUISE, V_TRACK, V_MAX))
    if a.real:
        print("--real: this drives the REAL wheels. Robot on the floor, clear lane, one person at the switch.")
        if input("type YES to continue: ").strip() != "YES":
            return
        S.USE_SIM_TIME = False
        GRIP_OPEN = PK.GRIP_OPEN = REAL_GRIP_OPEN         # real gripper values (team rule: gripper 200-700)
        PK.GRIP_CLOSE = REAL_GRIP_CLOSE
        print("real robot: gripper open %d / close %d" % (GRIP_OPEN, PK.GRIP_CLOSE))
    if SignalHandlerOptions is not None:
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    else:
        rclpy.init()   # Ctrl+C -> KeyboardInterrupt, ROS stays up so
    n = Mission()                                                # the zero-speed stop below still gets out
    n.vision = Vision(n)                                         # v2: camera processing in its own thread
    n.vision.start()
    ex = SingleThreadedExecutor(); ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    log_path = os.path.join(HERE, time.strftime("clear_lane_v3_%H%M%S.csv"))
    logf = open(log_path, "w", newline="")
    log = csv.writer(logf)
    log.writerow(["t", "state", "odom_x", "odom_y", "odom_yaw_deg", "lane_offset_of_robot", "note"])

    def mark(state, note=""):
        x, y = (n.pos or (float("nan"), float("nan")))
        off = lane_coords(n, x, y)[1] if n.lane_o and n.pos else float("nan")
        log.writerow([round(n.now(), 2), state, round(x, 3), round(y, 3), round(math.degrees(n.yaw or 0), 1),
                      round(off, 3), note])
        logf.flush()
        print("[%-8s] %s" % (state, note), flush=True)

    try:
        t0 = time.monotonic()
        while (n.yaw is None or n.cinfo is None or (S.USE_SIM_TIME and n.now() == 0)) and time.monotonic() - t0 < 15:
            time.sleep(0.1)
        if n.yaw is None or n.cinfo is None:
            print("missing odom / camera_info / clock - sim playing and landerpi_sim.launch.py running?"); return
        picker = PK.Picker(n)
        if not a.dry:
            n.boot_pose(); mark("INIT", "arm to the boot pose, gripper open")
        start = np.array(n.pos)
        start_pose = (n.pos[0], n.pos[1], n.yaw)
        r0 = n.look()                                   # v3: tape or no tape?
        if r0 is None:
            mark("ABORT", "no camera frame + TF"); return
        if r0[0].get("lane_ok") and r0[0].get("lane_width") is not None:
            n.mode = "lane"
            mark("MODE", "lane tape seen (width %.3f m): lane mode (as v2)" % r0[0]["lane_width"])
        else:
            global TAPE_HALF, DROP_OUT
            n.mode = "corridor"
            TAPE_HALF, DROP_OUT = 0.0, DROP_OUT_CORR       # no tape: the corridor edge is the line
            mark("MODE", "no lane tape: survey, pick the %.2f m route with the fewest cubes, clear it" % CORRIDOR_W)
            n.multi = True                                   # every cube per frame from here on
            cubes_o = survey(n, mark)                        # ---------- SURVEY ----------
            counts = route_counts(cubes_o, start_pose)       # ---------- CHOOSE ----------
            h = choose_route(counts)
            mark("CHOOSE", "route %+d deg (%d cube(s)) | cubes per route: %s" % (
                h, counts[h], ", ".join("%+d:%d" % (k, v) for k, v in counts.items())))
            if a.truth:
                import json
                tr = json.load(open(a.truth)).get("route") or {}
                if tr:
                    best_k = tr["cubes_in_best"]
                    got_k = tr["counts_per_heading"].get(str(h))
                    mark("CHECK", "truth: cheapest route %+d deg with %d cube(s); chosen %+d deg has %s in truth -> %s" % (
                        tr["best_heading_rel_deg"], best_k, h, got_k, "OK" if got_k == best_k else "WRONG ROUTE"))
                    tcubes = [c for c in json.load(open(a.truth)).get("cubes", []) if "robot_xy" in c]
                    x0, y0, yw = start_pose
                    cs, sn = math.cos(yw), math.sin(yw)
                    mapped = [(cs * (x - x0) + sn * (y - y0), -sn * (x - x0) + cs * (y - y0), col)
                              for (x, y, col) in cubes_o]                   # start frame = build_arena's robot frame
                    used, errs = set(), []
                    for tc in tcubes:
                        tx, ty = tc["robot_xy"]
                        best = min(((math.hypot(mx - tx, my - ty), i) for i, (mx, my, col) in enumerate(mapped)
                                    if col == tc["name"].lower() and i not in used), default=None)
                        if best is not None and best[0] < 0.06:
                            used.add(best[1]); errs.append(best[0])
                    mark("CHECK", "map: %d cubes mapped, truth %d | found %d, missed %d, extra %d | error mean %.1f cm, "
                         "max %.1f cm" % (len(mapped), len(tcubes), len(errs), len(tcubes) - len(errs),
                                         len(mapped) - len(errs), 100 * float(np.mean(errs)) if errs else float("nan"),
                                         100 * max(errs) if errs else float("nan")))
            yaw_h = S.wrap(start_pose[2] + math.radians(h))
            n.boot_pose()
            if a.dry:
                print("DRY: would turn %+d deg and clear that route" % h)
                return
            P.drive_to(n, start_pose[0], start_pose[1], yaw_h, v_max=V_MAX, timeout=40)   # turn in place
            n.lane_o = (start_pose[0], start_pose[1], yaw_h, CORRIDOR_W)
            outside, far_along = [], 0.0
            for (x, y, _col) in cubes_o:
                al, lat = lane_coords(n, x, y)
                if abs(lat) >= CORRIDOR_W / 2 + CUBE_HALF:
                    outside.append((x, y))
                elif ROUTE_MIN_ALONG < al < ROUTE_LEN:
                    far_along = max(far_along, al)
            run_corridor(n, picker, mark, start, start_pose, outside, far_along)
            return
        cleared, steps, placed_o, skip_look = 0, 0, [], False
        while steps < MAX_STEPS:
            steps += 1
            if skip_look:                                   # v2: just placed - no stop, cruise on while the arm goes home
                skip_look = False
                why, note = cruise(n, mark, start)
                mark("CRUISE", "stopped: %s (%s)" % (why, note))
                if why == "travel":
                    mark("ABORT", note); return
                if why == "cube":
                    color2, cube_o2, cz2 = n.cube_handoff
                    if not handle_cube(n, picker, color2, cube_o2, cz2, placed_o, mark):
                        return
                    cleared += 1
                    mark("PLACE", "%d cube(s) cleared - straight on to the next one" % cleared)
                    skip_look = True
                continue                                    # 'target' / 'lost': the LOOK below decides
            r = n.look()
            if r is None:
                mark("ABORT", "no camera frame + TF"); return
            lane, cubes, T_out = r
            target, lines = pick_cube(lane, cubes, T_out)
            seen = ", ".join("%s (%.2f, %+.2f)%s" % (c["color"], c["pos_fp"][0], c["pos_fp"][1],
                                                     " IN" if c["in_lane"] else " out") for c in cubes) or "none"
            mark("LOOK", "lane ok %s offset %s heading %s width %s | target %s | cubes: %s | flags: %s" % (
                lane.get("lane_ok"), lane.get("lane_offset"), lane.get("lane_heading_deg"), lane.get("lane_width"),
                lane.get("target_x"), seen, "; ".join(lane.get("flags", [])) or "-"))
            if a.dry:
                print("DRY: next state would be", "APPROACH %s cube" % target["color"] if target else
                      "PARK" if lane.get("target_x") and lane["target_x"] < PARK_SEE else "FOLLOW" if lane.get("lane_ok")
                      else "ABORT (no lane)")
                print("DRY: robot may sit up to %.3f m off the lane centre (body inside the lane)" % lane_limit(n))
                return
            if np.linalg.norm(np.array(n.pos) - start) > MAX_TRAVEL:
                mark("ABORT", "travelled more than %.1f m" % MAX_TRAVEL); return
            if n.lane_o is None:
                mark("ABORT", "lane never seen with both lines: can't keep the body inside it"); return
            for c in cubes:                                          # remember cubes already outside the lane
                if not c["in_lane"]:
                    o = P.to_odom(n, c["pos"][:2])
                    if all(math.hypot(o[0] - q[0], o[1] - q[1]) > 0.03 for q in placed_o):
                        placed_o.append((float(o[0]), float(o[1])))

            if target is not None:                                   # ---------- APPROACH ----------
                color, cz = target["color"], target["pos"][2]
                cx, cy = target["pos"][0], target["pos"][1]
                cube_o = P.to_odom(n, (cx, cy))
                if cx > BLIND_X + 0.03:                              # far: drive to it (continuous or a step)
                    if a.steps:
                        gx, gy, gyaw = goal_for(n, (cx, cy), (BLIND_X - 0.02, 0.0))
                        mark("APPROACH", "%s cube at %.2f m: step toward it" % (color, cx))
                        drive(n, gx, gy, gyaw, max_step=APPROACH_STEP)
                    else:
                        why, note = cruise(n, mark, start)
                        mark("CRUISE", "stopped: %s (%s)" % (why, note))
                        if why == "travel":
                            mark("ABORT", note); return
                        if why == "cube":                                   # no stop: straight into the approach
                            color2, cube_o2, cz2 = n.cube_handoff
                            if not handle_cube(n, picker, color2, cube_o2, cz2, placed_o, mark):
                                return
                            cleared += 1
                            mark("PLACE", "%d cube(s) cleared - straight on to the next one" % cleared)
                            skip_look = True
                    continue
                if not a.steps:                                      # concurrent: drive + arm together
                    if not handle_cube(n, picker, color, cube_o, cz, placed_o, mark):
                        return
                    cleared += 1
                    mark("PLACE", "%d cube(s) cleared - straight on to the next one" % cleared)
                    skip_look = True
                    continue
                mark("APPROACH", "%s cube at %.2f m: tracking it with the arm camera" % (color, cx))
                lost = 0
                for _ in range(30):                                  # aim -> look -> step, until in pick position
                    pred = P.to_robot(n, cube_o)
                    n.aim((pred[0], pred[1], cz))
                    r2 = n.look()
                    seen_c = match(r2[1], color, pred) if r2 else None
                    if seen_c:
                        cube_o, cz, lost = P.to_odom(n, seen_c["pos"][:2]), seen_c["pos"][2], 0
                    else:
                        lost += 1
                    cube_R = P.to_robot(n, cube_o)
                    gx, gy, gyaw = goal_for(n, cube_R, (GRASP_X, 0.0))
                    left, clamped = gap(n, gx, gy, gyaw)
                    mark("APPROACH", "%s cube at (%.3f, %+.3f)%s, %.3f m to go%s" % (
                        color, cube_R[0], cube_R[1], "" if seen_c else " (predicted)", left,
                        " (lane edge: the arm will reach sideways)" if clamped else ""))
                    if left < GRASP_TOL:
                        break
                    if lost >= LOST_MAX:
                        mark("APPROACH", "cube not seen %d looks in a row: last estimate (odometry)" % lost)
                        drive(n, gx, gy, gyaw, slow=True)
                        break
                    drive(n, gx, gy, gyaw, max_step=APPROACH_STEP, slow=left < 0.1)
                cube_R = P.to_robot(n, cube_o)                          # ---------- PICK ----------
                mark("PICK", "%s cube at (%.3f, %+.3f) base_link, z %.3f" % (color, cube_R[0], cube_R[1], cz))
                if not picker.pick(cube_R, cz):
                    mark("ABORT", "no IK solution for the pick"); return
                pos_r = lane_coords(n, *n.pos)[1]                       # ---------- PLACE ----------
                sgn = 1.0 if pos_r >= 0 else -1.0                      # the line nearer to the robot now
                side = "left" if sgn > 0 else "right"
                drop_o, moved = drop_spot(n, sgn, placed_o)
                mark("PLACE", "carrying the %s cube to the %s line (nearer, robot %+.3f m off centre)%s" % (
                    color, side, pos_r, " | spot moved along the lane: another cube there" if moved else ""))
                for _ in range(12):                                  # shift toward that line inside the lane, watch
                    drop_o, moved = drop_spot(n, sgn, placed_o)
                    drop_R = P.to_robot(n, drop_o)
                    n.aim((drop_R[0], drop_R[1], cz))
                    r2 = n.look()                                    # (re-measures the lane if both lines are seen)
                    note, blocked = "", False
                    if r2:
                        drop_o, moved = drop_spot(n, sgn, placed_o)
                        drop_R = P.to_robot(n, drop_o)
                        pt, dr = side_line_now(n, sgn)               # the side line, seen next to the spot?
                        la, lb = P.to_robot(n, pt), P.to_robot(n, (pt[0] + 0.3 * dr[0], pt[1] + 0.3 * dr[1]))
                        pred_y = la[1] + (drop_R[0] - la[0]) * (lb[1] - la[1]) / max(1e-6, lb[0] - la[0])
                        best = None
                        for ln in lane_lines_all(r2[0]):
                            y = y_at(ln, drop_R[0])
                            if abs(y - pred_y) < LINE_GATE and (best is None or abs(y - pred_y) < abs(best - pred_y)):
                                best = y
                        if best is not None:
                            drop_R = np.array([drop_R[0], best + sgn * DROP_OUT])
                            drop_o = P.to_odom(n, drop_R)
                            note = " | %s line seen at %+.3f m" % (side, best)
                        for c in r2[1]:                              # cubes on the floor at the spot (not the held one)
                            if c["pos"][2] > cz + 0.02:
                                continue
                            o = P.to_odom(n, c["pos"][:2])
                            if math.hypot(o[0] - drop_o[0], o[1] - drop_o[1]) < CLEAR_R:
                                placed_o.append((float(o[0]), float(o[1])))
                                note += " | %s cube at the spot: moving the spot along the lane" % c["color"]
                                blocked = True
                                break
                    along, _ = lane_coords(n, *n.pos)                # as far toward that line as the lane allows
                    gx, gy = lane_to_odom(n, along, sgn * lane_limit(n))
                    left, _ = gap(n, gx, gy, n.lane_o[2])
                    mark("PLACE", "drop spot (%.3f, %+.3f) robot frame, body %.3f m from its lane limit%s" % (
                        drop_R[0], drop_R[1], left, note))
                    if blocked:
                        continue
                    if left < GRASP_TOL:
                        break
                    drive(n, gx, gy, n.lane_o[2], max_step=APPROACH_STEP)
                ok = False
                base_R = P.to_robot(n, drop_o)                       # the last refined spot (DROP_OUT beyond the line)
                for out in (DROP_OUT, 0.035, 0.030):                 # closer to the line if the arm can't reach
                    R2 = np.array([base_R[0], base_R[1] - sgn * (DROP_OUT - out)])
                    ok = picker.place_at((float(R2[0]), float(R2[1])), cz)
                    if ok:
                        drop_o, drop_R = P.to_odom(n, R2), R2
                        break
                    mark("PLACE", "no IK at %.3f m beyond the line: trying closer" % out)
                if ok:
                    cleared += 1
                    placed_o.append((float(drop_o[0]), float(drop_o[1])))
                mark("PLACE", ("placed at (%.3f, %+.3f), %d cube(s) cleared" % (drop_R[0], drop_R[1], cleared)) if ok
                     else "no IK solution for the place - cube still held")
                if not ok:
                    return
                n.boot_pose()                                         # look again from here, go to the next one
                continue

            tx = lane.get("target_x")                                # ---------- PARK ----------
            if tx is not None and tx < PARK_SEE:
                gx, gy, gyaw = goal_for(n, (tx + TARGET_IN, lane.get("lane_offset") or 0.0), (0.0, 0.0))
                mark("PARK", "purple line %.2f m ahead: drive %.2f m into the target box" % (tx, tx + TARGET_IN))
                drive(n, gx, gy, gyaw)
                mark("DONE", "in the target box, %d cube(s) cleared" % cleared)
                return
            if not a.steps:                                            # ---------- CRUISE ----------
                why, note = cruise(n, mark, start)
                mark("CRUISE", "stopped: %s (%s)" % (why, note))
                if why == "travel":
                    mark("ABORT", note); return
                if why == "cube":                                   # no stop: straight into the approach
                    color2, cube_o2, cz2 = n.cube_handoff
                    if not handle_cube(n, picker, color2, cube_o2, cz2, placed_o, mark):
                        return
                    cleared += 1
                    mark("PLACE", "%d cube(s) cleared - straight on to the next one" % cleared)
                    skip_look = True
                continue
            off = lane.get("lane_offset") or 0.0                       # ---------- FOLLOW (--steps) ----------
            gx, gy, gyaw = goal_for(n, (STEP, off), (0.0, 0.0))
            mark("FOLLOW", "step %.2f m toward the lane centre (offset %+.3f m)" % (STEP, off))
            drive(n, gx, gy, gyaw)
        mark("ABORT", "too many steps")
    except KeyboardInterrupt:
        mark("ABORT", "Ctrl+C")
    finally:
        n.stop()
        logf.close()
        print("log:", log_path)
        ex.shutdown()                    # stop the spin thread before exit (else: "terminate called ... Aborted")
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
