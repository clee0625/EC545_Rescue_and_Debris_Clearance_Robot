#!/usr/bin/env python3
"""
find_near_cube_v10.py (CJ 2026-11-25) = v9 + two fixes:
  1. SCAN IGNORES DETECTIONS THAT CANNOT BE THE CUBE IN FRONT (CJ: "sometimes the robot looks far away to the left and fails"). Shadow runs
     014745-014929: the boot-pose wide look twice reported "green cube at (0.394, +0.233, -0.014)", 46 cm away and 2.5 cm higher than a
     cube on the floor (-0.039); the scan stopped there, the confirm look found nothing, FAIL. v10: a detection counts only if its centre
     height is within --z-tol (0.018 m) of the floor-cube height AND it is within --near-max (0.32 m) of base_link. Anything else is
     printed as "ignored" and the scan goes on to the near poses. If nothing near is found, the nearest ignored detection of the right
     height is used as before (it needs the wheels: with --no-drive that ends in FAIL). The red cube of run 011814 (0.38 m away) would now
     be ignored in favour of the near poses too.
  2. LOG SURVIVES A POWER CUT. Three runs lost their r6 log to the power switch. v10 writes every row to the file at once and a background
     thread syncs the file to the SD card once a second (the control loop never waits for the card).
Everything else = v9 (keep-running clamp by default; --on-stall abort for v8's stops). Not run on the robot yet.
Below: the v9 description, unchanged.

find_near_cube_v9.py (CJ 2026-11-25) = v8 + KEEP RUNNING instead of the stall / hard-gap aborts (--on-stall clamp, default; CJ: "let the
model do it, not abort"). Why the aborts go: of the stops so far, two were false (run 004645: normal 0.26 s servo delay; run 013537:
the shoulder's steady 25-42 pulse sag while r6 hovered), and the real ones were all in r6's lift, which our lift (v7) now replaces.
  CLAMP: on servos 2, 3 and 4 the command sent is kept within --lead (70) pulses of the MEASURED position, and SY's guard is told the
  clamped value (so its command cannot run away while a servo is held up). r6 keeps running and can try again; a servo that is blocked
  is pushed with at most a 70-pulse error instead of an ever-growing one. A line "pinned: ..." is printed about once a second while it
  applies. 70 = above the ~44 pulses a servo trails at the guard's full speed, below the 80 of the old hard stop (choice).
  Still stops the run: a servo above 40 C (checked every 90 steps), 6 missing servo reads in a row, the 20 s episode limit, Ctrl+C.
  --on-stall abort = v8 (stall rule + hard gap).
Not run on the robot yet.
  python3 -u find_near_cube_v9.py --real --no-drive --policy live --j5 0.8 --colors green --home-speed 80 --start waypoint --start-pose 730 130 100 --j1-tol 0.04
Below: the v8 description, unchanged.

find_near_cube_v8.py (CJ 2026-11-25) = v7 + HOME AFTER THE LIFT (--after-lift home, default; CJ: "make it go home after grabbing").
v7 run r6_run_1121_012129.csv: find -> r6 reach + close -> our lift worked (elbow 117 -> 225 for a target of 237, shoulder sagged
294 -> 283, fingertips +2.5 cm by the arm model).
  HOME: after "LIFT done" the arm goes to the boot pose [500, 730, 130, 100, 500] with the gripper still closed, as ONE slow move like
  jog.py's "go home" (--home-speed 40 pulses/s = jog.py's speed; ~11 s from the lift pose). gaze.py model of that straight joint path:
  the fingertips rise all the way (-0.022 -> +0.116 m in base_link) and stay 0.13-0.21 m ahead of base_link.
  The shoulder has to raise the arm WITH the cube, which it did not manage inside r6's lift; so the move is watched at ~10 reads per
  second and stopped (arm told to hold its measured pose) if a servo is more than --home-gap (70) pulses behind where the move should
  be for 10 reads in a row, or a servo is hotter than 40 C. Rows with phase "home" go to the log.
  --after-lift hold = v7 (stay at the lift pose).
  START FROM A WAYPOINT (--start waypoint; default is still straight-up; CJ: no trip to all-500 and back down). r6 was trained from
  straight-up (all 500) and r6_run.py moves there first (4 s), then r6 spends ~4 s coming down. With --start waypoint the arm goes from
  the finder's last camera pose straight to a pose r6 passed through in the three good runs, --start-pose S2 S3 S4 (default 445 405 250:
  commanded pulses at steps 60-150 of runs 005826 / 011037 / 012129 were 446-414, 464-340, 321-182), servo 1 already at the cube's
  bearing (SY's rule), servo 5 at 500, over --start-s (2.5 s); r6 and SY's guard then start from there. The tip-position anchor (v5)
  is taken at that pose. gaze.py model: on the way there the fingertips rise from 0.11 to 0.22 m above base_link.
  UNTESTED and outside what r6 saw in training (it starts at rest there; in its own runs it passes through moving): first run with a
  hand on the switch. If r6 misbehaves from the waypoint, drop the flag.
Not run on the robot yet.
  python3 -u find_near_cube_v8.py --real --no-drive --policy live --j5 0 --colors green
  python3 -u find_near_cube_v8.py --real --no-drive --policy live --j5 0 --colors green --start waypoint
Below: the v7 description, unchanged.

find_near_cube_v7.py (CJ 2026-11-25) = v6 + OUR LIFT after r6's close (--lift ours, default). Why: in three live runs r6 reached and closed,
then the shoulder (servo 2) did not rise for the lift (measured 301-331 against commands of 380-416; a slow +30 jog with empty jaws
stopped 16-17 short; servo 2 went from 26 to 38 C). In jog.py from the stop pose, with the cube in the gripper, the ELBOW rose 64 -> 107
(two "3 30" + "4 -15" pairs, 10-11 short = its usual gap), the cube came off the table, and the shoulder stayed where it was. Also the
gripper read 402 with the cube against 403 / 409 empty, so r6's jaw input says "nearly shut" and r6 may open again.
  CLOSE: from the step r6 commands the close, the arm command is frozen (r6 starts raising the shoulder while the gripper is still
  closing: run 005826) and the stall / hard-gap stops are off (at most 40 steps).
  LIFT: once r6's close command has held --lift-after steps (10) and the gripper reading has stopped changing (or after 40 steps), r6
  stops and ONE move goes out from the MEASURED pose: elbow + --lift-elbow (120) and wrist + --lift-wrist (-60) pulses over --lift-s
  (2.5 s), servos 1, 2 and 5 at their measured values (as in the jog test), gripper left closed. gaze.py model from the stop pose of
  run 011037: fingertips +4.1 cm up, +5.6 cm forward. Then it reads back and keeps that command (no "hold at the measured pose").
  It does NOT check that the cube is in the gripper (the gripper reading cannot tell). --lift policy = v6 (r6 does the lift).
  The log gets rows with phase "lift" (time, measured pulses, lift target) at ~10 per second.
Not run on the robot yet.
  python3 -u find_near_cube_v7.py --real --no-drive --policy live --j5 0
Below: the v6 description, unchanged.

find_near_cube_v6.py (CJ 2026-11-25) = v5 + two options from the live run r6_run_1121_005826.csv (r6 closed on the cube, but CJ: the
gripper was not lined up with it: off-centre and turned against the cube's faces; the log had the measured tip within ~5 mm of the cube
position given to the policy, so the error is in that position and / or the arm model, and in the wrist roll):
  --j5 RAD            wrist-roll limit of SY's guard (+-RAD). Default 0.5 = r6_run.py's value: r6 drives joint 5 to that limit whatever
                      the cube's orientation (SY's note in r6_run.py). --j5 0 keeps the jaws straight (servo 5 at 500): use it with the
                      cube placed square to the robot.
  --obj-offset DX DY  metres, added to the cube position (base_link: x forward, y left) before it goes to the policy and to the servo-1
                      rule. To be set from runs where the miss is measured: gripper lands d m BEYOND the cube -> DX = -d; d m SHORT ->
                      DX = +d; d m to the LEFT of the cube (seen from behind the robot) -> DY = -d; to the RIGHT -> DY = +d.
                      Default 0 0 = v5. The finder's own box check uses the camera position without the offset.
Everything else = v5. Not run on the robot yet.
  python3 -u find_near_cube_v6.py --real --no-drive --policy live --j5 0
  python3 -u find_near_cube_v6.py --real --no-drive --policy live --j5 0 --obj-offset -0.015 0
Below: the v5 description, unchanged.

find_near_cube_v5.py (CJ 2026-11-25) = v4 + two changes from the live run r6_run_1121_005105.csv (r6 closed the gripper on air ~3.5 cm
short of the cube, then the stall stop ended the run at the start of the lift):
  1. TIP POSITION FROM THE MEASURED JOINTS (--tcp measured, default). SY's loop took the TCP from TF, and TF on the robot is built from
     the COMMANDED joints; the servos follow ~0.26 s late. When r6 closed, the wrist was 53-55 pulses (13 deg) behind its command: the
     commanded pose had the fingertips at x 0.171-0.174 m, the measured pose at x 0.137-0.138 m (gaze.py arm model). v5: TF is read ONCE
     with the arm still (live: at straight-up, commanded all 500), which gives the TCP's fixed place on the last arm link; after that
     TCP = arm model (gaze.py, Hiwonder DH) at the MEASURED pulses x that fixed place. Joint 5 is mirrored with the joint signs.
     --tcp tf = SY's original (v4). The log gets 6 more columns at the end: tcpm_x/y/z (measured, used) and tcptf_x/y/z (TF).
  2. STALL WINDOW --stall-steps 16 (v4: 8 = ~0.25 s, about the servo delay): in that run the shoulder had not moved 0.36 s after its
     command reversed (earlier log: 14-21 pulses moved 0.36 s after a start). 16 steps = ~0.5 s. The hard stop (gap > 80 for 3 steps)
     is unchanged.
Both are CJ's choices from two logs; SY to confirm (1 changes an input of his loop). Not run on the robot yet.
  python3 -u find_near_cube_v5.py --real --no-drive                  # find + r6 SHADOW
  python3 -u find_near_cube_v5.py --real --no-drive --policy live    # find + r6 LIVE
Below: the v4 description, unchanged.

find_near_cube_v4.py (CJ 2026-11-25) = v3 + two changes from the live run of 2026-11-25 (log r6_run_1121_004645.csv: stopped after 3.4 s,
"servo 4 is >25 pulses from its command for 8 steps", although servo 4 was following):
  1. STALL STOP = "not moving", not "behind" (--stall-rule moving, default). In that log the servos followed at the commanded speed
     (167 pulses/s = the guard's 0.7 rad/s) about 0.26 s late, i.e. ~44 pulses behind during any full-speed move, so SY's rule (gap > 25
     for 8 steps) stops every fast move. v4: stop when a servo is > --max-gap (25) from its command for 8 steps AND its measured position
     changed by less than --stall-move (3) pulses over those 8 steps; plus a hard stop when the gap is > --hard-gap (80) for 3 steps.
     --stall-rule sy = SY's original rule (v3).
  2. SERVO-1 ARRIVAL TOLERANCE --j1-tol 0.025 rad (SY's guard default 0.01 = 2.4 pulses): servo 1 sat at 497 for a target of 501 (it did
     not move for a 4-pulse change), so the guard waited its full 3 s time limit before the arm started. 0.025 rad = 6 pulses = ~3.5 mm
     sideways at the cube (jaw slack ~9 mm each side, j1rule_real.py). --j1-tol 0.01 = SY's value.
Thresholds 3 / 80 / 0.025 are CJ's choices from ONE log; SY to confirm. Everything else = v3. Not run on the robot yet.
  python3 -u find_near_cube_v4.py --real --no-drive                  # find + r6 SHADOW
  python3 -u find_near_cube_v4.py --real --no-drive --policy live    # find + r6 LIVE
Below: the v3 description, unchanged.

find_near_cube_v3.py (CJ 2026-11-25) = v2, but r6 runs INSIDE this program right after our CONFIRM (CJ: "replace SY's survey with ours").
v2 started r6_run.py as a second program: it asked Enter, moved the arm to its own look pose and asked `go` again. v3 imports r6_run.py
(not changed) for its node (servo reads in one request, send, TCP, ONNX session) and SY's StabilityGuard, and runs SY's control loop
(copied from r6_run.py R6.run(), md5 3270a11f, from 'p0, t0_ = self.read_retry' to the end; only the prompts / look pose / survey /
staging before it are left out). Order: our SCAN -> CONFIRM (-> POSITION) -> [live: GRAB was typed at the start] straight-up 4 s,
gripper open -> r6 + guard for up to 20 s. No second look, no second prompt.
  python3 -u find_near_cube_v3.py --real --no-drive                  # find + r6 SHADOW (nothing sent by the r6 loop)
  python3 -u find_near_cube_v3.py --real --no-drive --policy live    # find + r6 LIVE
Below: the v2 description, unchanged.

find_near_cube_v2.py (CJ 2026-11-25) = find_near_cube.py + hand-over to SY's r6_run.py (--runner r6, the default here): our scan / confirm /
base nudge find the cube, then r6_run.py --obj x y runs r6 with SY's servo-1 rule and stability guard (r6_run's own survey is skipped).
With --runner r6 the policy box is r6_run's staging window (x 0.17-0.225, |y| <= 0.05 m); --obj-x / --tol-x / --tol-y change it.
r6_run.py is NOT changed: it is called as a separate program (it asks Enter and `go` itself in live mode). Its log goes next to this file.
  python3 -u find_near_cube_v2.py --real --no-drive                  # find + r6_run SHADOW (nothing sent by r6_run)
  python3 -u find_near_cube_v2.py --real --no-drive --policy live    # find + r6_run --live (asks GRAB here, then Enter / go in r6_run)
  --runner policy_node = find_near_cube.py behaviour (ft5 through policy_node.py, needs --onnx).
Below: the find_near_cube.py description, unchanged.

find_near_cube.py (CJ 2026-11-24) - EC601: find a cube that is CLOSE to the LanderPi (right in front or beside it, possibly in the
boot-pose blind zone < ~0.22 m), put it where the grasp policy was trained, then hand over to the model (policy_node.py).
Built from clear_lane_v5b.py (imported, not changed): its still look (stop -> settle -> fresh frame -> estimate.py in base_link),
camera aiming (gaze.py), the v4 LIVE GRAB loop (aim -> fresh look -> correct, wide look from the boot pose if the aimed look misses,
back up if too close), and drive_to5 (go-to-pose with the v5 speed floor on the real robot).

States (printed and logged to find_near_cube_<time>.csv):
  SCAN     arm only, wheels still. Boot-pose wide look (sees ~0.28-0.95 m ahead), then the camera is aimed (gaze.py) at floor
           points around the turntable: a near ring (r 0.15 m, bearings -45..+45 deg) and a far ring (r 0.26 m, -90..+90 deg).
           Stops at the first cube on the floor (or scans everything with --full-scan and takes the nearest).
  CONFIRM  aimed look at the cube (v5b live look). Cube inside the policy box (base_link x OBJ_X +- TOL_X, |y| <= TOL_Y)?
           -> HANDOFF. Not inside -> POSITION. Not seen -> wide look from the boot pose -> back up BACKUP_STEP if it is closer
           than NEAR_X -> else FAIL.
  POSITION base turns to face the cube and moves so the cube lands at (OBJ_X, 0) in base_link (drive_to5), then CONFIRM again.
           At most MAX_FIX corrections and MAX_MOVE metres per move. --no-drive: never moves the wheels (reports and stops).
  HANDOFF  writes find_near_cube_<time>.json (cube in base_link) and runs policy_node.py with object_source:=param and that
           position (the policy then holds it, as in training with the camera blind zone on). Arm left at the confirm pose;
           policy_node moves it to straight-up first (live mode only).
Policy box: ft5 was trained with the cube at x 0.20 +- 0.04, y +- 0.06 m (cam_ft5.qsub LP_OBJX=0.20, cfg_lift.py pose_range,
ft5's LP_OBJY_HALF default 0.06). TOL_X / TOL_Y are tighter to leave room for the camera and odometry errors (choice).

Run (robot container, IK service not needed; the ft5 ONNX on the robot):
  python3 -u find_near_cube.py --real --no-drive                         # scan + confirm only, wheels never move, no policy
  python3 -u find_near_cube.py --real --onnx ~/policy.onnx               # + base nudge + policy_node in SHADOW mode (sends nothing)
  python3 -u find_near_cube.py --real --onnx ~/policy.onnx --policy live # policy_node LIVE (asks again before it starts)
Sim (WSL, Isaac Sim playing, landerpi_sim.launch.py): python3 find_near_cube.py --onnx /path/policy.onnx
REAL ROBOT: --real asks for YES (the arm moves; the wheels move unless --no-drive). Gripper open 201 (team range 200-700).
UNVERIFIED: the sweep poses have not been run on the real arm or in sim; first run on the stand with --no-drive.
"""
import argparse, csv, json, math, os, subprocess, sys, threading, time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import clear_lane_v5b as CL          # noqa: E402  (sets OPENBLAS_NUM_THREADS=1 before numpy, adds the perception paths)
import numpy as np                   # noqa: E402
import rclpy                         # noqa: E402
from rclpy.executors import SingleThreadedExecutor   # noqa: E402
from rclpy.time import Time          # noqa: E402

S, P, PK, G = CL.S, CL.P, CL.PK, CL.G

OBJ_X = 0.20            # m, base_link x where the policy expects the cube (ft5 training nominal)
TOL_X, TOL_Y = 0.025, 0.04   # m, accepted |x - OBJ_X| and |y| before the hand-over (training range +-0.04 / +-0.06) (choice)
FLOOR_Z = -0.039        # m, cube centre on the floor in base_link (30 mm cube, base_link 0.054 m up; policy_node default)
NEAR_RING = (0.15, (-45, -20, 0, 20, 45))          # (radius from the turntable axis m, bearings deg) (choice)
FAR_RING = (0.26, (-90, -60, -30, 0, 30, 60, 90))  # (choice)
MAX_FIX = 3             # POSITION -> CONFIRM rounds (choice)
MAX_MOVE = 0.60         # m, refuse a base move longer than this: the cube is meant to be close (choice)
NEAR_MAX = 0.32         # m, v10: a detection farther than this from base_link does not end the scan (choice; near ring 0.19, far ring 0.30)
Z_TOL = 0.018           # m, v10: a detection whose centre is not within this of FLOOR_Z is not a cube on the floor (choice; real cubes
                        # read -0.039..-0.043, the false one -0.014)
FACE_MIN = math.radians(8)   # turn to face the cube only if it is more than this off straight ahead (choice)
BACKUP_STEP, NEAR_X, MAX_BACKUPS = CL.BACKUP_STEP, CL.NEAR_X, 2   # v5b values (0.08 m, 0.30 m)
LIVE_GATE, WIDE_GATE = CL.LIVE_GATE, CL.WIDE_GATE                  # v5b values (0.15 m, 0.30 m)
R6_RUN = os.path.expanduser("~/ec545/r6_test/r6_run.py")   # v2: SY's r6 runner (on the robot)
R6_BOX = (0.1975, 0.0275, 0.05)                              # v2: r6_run.py staging window x 0.17-0.225, |y| <= 0.05 (SY's defaults) as (x, tol_x, tol_y)
POLICY_NODE = os.path.join(HERE, "..", "..", "real_demo", "robot_home", "perception", "policy_node.py")
ROBOT_HOME = os.path.join(HERE, "..", "..", "real_demo", "robot_home")   # servo_check.py (policy_node joint_source:=service)


class Finder(CL.Mission):
    """v5b Mission with a cube-only look (no lane detection: faster on the Pi)."""

    def __init__(self, colors):
        super().__init__()
        self.colors = colors

    def process(self, r, d):
        try:
            try:
                tr = self.tfb.lookup_transform("base_footprint", d.header.frame_id, Time.from_msg(d.header.stamp))
            except Exception:  # noqa: BLE001
                tr = self.tfb.lookup_transform("base_footprint", d.header.frame_id, Time())
            to = self.tfb.lookup_transform("base_link", "base_footprint", Time())
        except Exception:  # noqa: BLE001
            return None
        T, _ = CL.to_optical(CL.quat_to_T(tr.transform.translation, tr.transform.rotation))
        T_out = CL.quat_to_T(to.transform.translation, to.transform.rotation)
        K = np.array(self.cinfo.k, float).reshape(3, 3)
        rgb, dep = CL.img_to_np(r), CL.img_to_np(d)
        s_ = CL.VISION_STRIDE                                 # every 2nd pixel, K scaled (v4)
        if s_ > 1:
            rgb, dep, K = rgb[::s_, ::s_], dep[::s_, ::s_], K.copy()
            K[0, 0] /= s_; K[1, 1] /= s_
            K[0, 2] = (K[0, 2] + 0.5) / s_ - 0.5; K[1, 2] = (K[1, 2] + 0.5) / s_ - 0.5
        cubes = CL.estimate(rgb, dep, K, T, d.encoding, colors=self.colors, T_out_base=T_out, out_frame="base_link")
        return {}, [c for c in cubes if c["pos"][2] < 0.0], T_out       # floor only (as v5b match_gate)


def set_scan_limits(near_max, z_tol):
    """v10: --near-max / --z-tol"""
    global NEAR_MAX, Z_TOL
    NEAR_MAX = NEAR_MAX if near_max is None else float(near_max)
    Z_TOL = Z_TOL if z_tol is None else float(z_tol)


def scan_points():
    pts = []
    for r, bearings in (NEAR_RING, FAR_RING):
        for b in bearings:
            a = math.radians(b)
            pts.append(("r%.2f %+d deg" % (r, b), (G.AX + r * math.cos(a), r * math.sin(a), FLOOR_Z)))
    return pts


def in_box(c):
    return abs(c[0] - OBJ_X) <= TOL_X and abs(c[1]) <= TOL_Y


def scan(n, mark, full):
    """SCAN: boot-pose wide look, then aimed looks around the turntable. Returns (colour, cube odom xy, z, detection) or None."""
    found, far = [], []

    def take(where, cubes):
        for c in cubes:
            d = math.hypot(c["pos"][0], c["pos"][1])
            e = (d, c["color"], P.to_odom(n, c["pos"][:2]), c["pos"][2], c)
            ok_z = abs(c["pos"][2] - FLOOR_Z) <= Z_TOL
            if ok_z and d <= NEAR_MAX:                       # v10: only a floor cube within reach counts
                found.append(e)
                mark("SCAN", "%s: %s cube at (%.3f, %+.3f, %.3f) base_link" % (where, c["color"], *c["pos"][:3]))
            else:
                if ok_z:
                    far.append(e)
                mark("SCAN", "%s: ignored %s at (%.3f, %+.3f, %.3f): %s" % (where, c["color"], *c["pos"][:3],
                     "%.2f m away (> %.2f)" % (d, NEAR_MAX) if ok_z else "centre %.3f m is not floor-cube height (%.3f +- %.3f)" % (
                         c["pos"][2], FLOOR_Z, Z_TOL)))

    n.boot_pose()
    r = n.look()
    take("boot-pose wide look", r[1] if r else [])
    if found and not full:
        return min(found, key=lambda f: f[0])[1:]
    for name, pt in scan_points():
        if not n.aim(pt):
            mark("SCAN", "%s: no camera pose (gaze.py) - skipped" % name)
            continue
        r = n.look()
        if r is None:
            mark("SCAN", "%s: no frame / TF" % name)
            continue
        take("aimed at " + name, r[1])
        if not r[1]:
            mark("SCAN", "%s: nothing" % name)
        if found and not full:
            break
    if found:
        return min(found, key=lambda f: f[0])[1:]
    if far:                                                  # v10: nothing near: the nearest far floor cube (needs the wheels)
        f = min(far, key=lambda f: f[0])
        mark("SCAN", "nothing within %.2f m: taking the %s cube %.2f m away" % (NEAR_MAX, f[1], f[0]))
        return f[1:]
    return None


def confirm(n, mark, color, cube_o, cz, drive_ok):
    """v5b LIVE look: aim at the cube, fresh still frame, same colour within LIVE_GATE; wide look; back up if close.
    Returns (cube odom xy, z, detection) or None."""
    backups = 0
    while True:
        cube_R = P.to_robot(n, cube_o)
        seen, how = None, "aimed look"
        if n.aim((cube_R[0], cube_R[1], cz)):
            r = n.look()
            seen = CL.match_gate(r[1], color, cube_R, LIVE_GATE) if r else None
        if seen is None:
            n.boot_pose()
            r = n.look()
            seen = CL.match_gate(r[1], color, cube_R, WIDE_GATE) if r else None
            how = "wide look (boot pose)"
        if seen is not None:
            mark("CONFIRM", "%s: %s cube at (%.3f, %+.3f, %.3f) base_link" % (how, color, *seen["pos"][:3]))
            return P.to_odom(n, seen["pos"][:2]), seen["pos"][2], seen
        if drive_ok and backups < MAX_BACKUPS and cube_R[0] < NEAR_X:
            backups += 1
            bx, by = n.pos[0] - BACKUP_STEP * math.cos(n.yaw), n.pos[1] - BACKUP_STEP * math.sin(n.yaw)
            mark("CONFIRM", "%s cube not in view (estimate %.3f m ahead): backing up %.2f m (%d/%d)" % (
                color, cube_R[0], BACKUP_STEP, backups, MAX_BACKUPS))
            CL.drive_to5(n, bx, by, n.yaw, v_max=CL.V_MAX * 0.6)
            continue
        mark("CONFIRM", "%s cube not found near (%.3f, %+.3f)" % (color, cube_R[0], cube_R[1]))
        return None


def position(n, mark, cube_o):
    """POSITION: turn to face the cube and move so it lands at (OBJ_X, 0) in base_link. False if refused / not reached."""
    cube_R = P.to_robot(n, cube_o)
    bearing = math.atan2(cube_R[1], cube_R[0])
    dyaw = bearing if abs(bearing) > FACE_MIN else 0.0
    gx, gy, gyaw = CL.goal_for(n, cube_R, (OBJ_X, 0.0), dyaw)
    dist = math.hypot(gx - n.pos[0], gy - n.pos[1])
    if dist > MAX_MOVE:
        mark("POSITION", "move of %.2f m refused (> MAX_MOVE %.2f): cube at (%.3f, %+.3f) is not close" % (
            dist, MAX_MOVE, cube_R[0], cube_R[1]))
        return False
    mark("POSITION", "cube at (%.3f, %+.3f): turn %+.0f deg, move %.3f m so it lands at (%.2f, 0)" % (
        cube_R[0], cube_R[1], math.degrees(dyaw), dist, OBJ_X))
    n.boot_pose()                                             # arm home (camera forward) while the base moves
    ok = CL.drive_to5(n, gx, gy, gyaw, v_max=CL.V_MAX * 0.6)
    n.stop()
    return ok


def r6_args(a):
    """v3: r6_run.py's defaults (its main(), md5 3270a11f) as a namespace for its R6 node."""
    import argparse as _ap
    r6_dir = os.path.dirname(os.path.abspath(os.path.expanduser(a.r6_run)))
    return _ap.Namespace(live=(a.policy == "live"), onnx=os.path.expanduser(a.onnx) if a.onnx else os.path.join(r6_dir, "r6_policy.onnx"),
                         out=os.path.join(HERE, time.strftime("r6_run_%m%d_%H%M%S.csv")), obj=None, signs=[1.0, 1.0, 1.0, 1.0, -1.0],
                         open_pulse=201.0, close_pulse=410.0, episode_s=20.0, send_dur=0.08, max_gap=a.max_gap, temp_max=40.0, held_dz=0.035,
                         color="red", wmin=0.02, wmax=0.045, j5=a.j5,   # v6: --j5
                         stall_rule=a.stall_rule, stall_move=a.stall_move, hard_gap=a.hard_gap, j1_tol=a.j1_tol,   # v4
                         lift=a.lift, lift_elbow=a.lift_elbow, lift_wrist=a.lift_wrist, lift_s=a.lift_s, lift_after=a.lift_after,   # v7
                         after_lift=a.after_lift, home_speed=a.home_speed, home_gap=a.home_gap,                                  # v8
                         start=a.start, start_pose=a.start_pose, start_s=a.start_s,                                              # v8
                         on_stall=a.on_stall, lead=a.lead,                                                                       # v9
                         tcp_src=a.tcp, stall_steps=a.stall_steps)                                           # v5


def run_r6(a, det):
    """v3: SY's r6 control loop in this process, on the cube we found (r6_run's own survey / staging / prompts are not used)."""
    r6_dir = os.path.dirname(os.path.abspath(os.path.expanduser(a.r6_run)))
    sys.path.insert(0, r6_dir)
    import r6_run as R6M                                        # SY's file, imported, not changed

    class R6Ours(R6M.R6):
        def control(self, obj_xy):
            a = self.a
            np_ = R6M.np
            o = dict(pos=[obj_xy[0], obj_xy[1], -0.039], shape="cuboid", width=0.03, height=0.03, length=0.03, heading_ok=False)  # = r6_run --obj
            obj_pos, desc, lying = R6M.object_features(o)
            print(f"object (frozen): {np_.round(obj_pos, 3).tolist()}")
            # ---------------- from here: r6_run.py R6.run() (md5 3270a11f), unchanged except R6M. / np_ prefixes ----------------
            p0, t0_ = self.read_retry(temp=True)
            if p0 is None:
                raise SystemExit("servo read failed")
            print("temps:", t0_)
            if any(t is not None and t > a.temp_max for t in t0_):
                raise SystemExit(f"HOT servo (> {a.temp_max} C): stop")
            start_cmd = [500.0] * 5                              # v8: what the arm is commanded to when r6 starts (TCP anchor)
            if a.live and a.start == "waypoint":                 # v8: straight to a pose on r6's own path, servo 1 at the cube's bearing
                psi = math.atan2(obj_pos[1] - R6M.PIVOT_XY[1], obj_pos[0] - R6M.PIVOT_XY[0])
                wp = [500.0 + self.sign[0] * max(-1.9, min(1.9, psi)) * R6M.PULSE_PER_RAD] + [float(v) for v in a.start_pose] + [500.0]
                start_cmd = [min(R6M.LIMITS[i][1], max(R6M.LIMITS[i][0], wp[i])) for i in range(5)]
                z_wp = float(G.tip_pos(start_cmd)[2])
                if z_wp < 0.08:
                    raise SystemExit(f"v8: --start-pose puts the fingertips {z_wp:+.3f} m above base_link (< 0.08): refused")
                print(f"v8: start from the waypoint {[round(v) for v in start_cmd]} (no straight-up), gripper open, {a.start_s:.1f} s")
                self.send(start_cmd, a.open_pulse, a.start_s); self.wait(a.start_s + 0.6)
            elif a.live:
                print("straight-up (500 x5), gripper open, 4 s")
                self.send([500] * 5, a.open_pulse, 4.0); self.wait(4.5)
            p, _ = self.read_retry()
            if p is None:
                raise SystemExit("servo read failed")
            q = np_.array([self.sign[i] * (p[i] - 500.0) / R6M.PULSE_PER_RAD for i in range(5)])

            # ---------------- v5: TCP from the MEASURED joints ----------------
            def model_pulses(pp):                                # robot pulses -> the model's convention (joint signs; joint 5 mirrored)
                return [500.0 + self.sign[i] * (float(pp[i]) - 500.0) for i in range(5)]

            def f5(pm):                                          # last arm link (DH frame 5) in the arm frame, gaze.py model
                return G._frames(list(pm))[4]

            K = None                                             # the TCP's fixed place on the last arm link (homogeneous)
            if a.tcp_src == "measured":
                tcp0, t_w = None, time.time()
                while tcp0 is None and time.time() - t_w < 5.0:
                    rclpy.spin_once(self, timeout_sec=0.05)
                    try:
                        tcp0 = self.tcp()
                    except Exception:  # noqa: BLE001
                        pass
                if tcp0 is None:
                    raise SystemExit("v5: no TF base_link -> guide_rod_link within 5 s (needed once to place the TCP on the arm model)")
                anchor = model_pulses(start_cmd) if a.live else model_pulses(p)   # live: the command is start_cmd here (v8); shadow: arm still, command ~ measured
                K = np_.linalg.inv(f5(anchor)) @ np_.r_[np_.asarray(tcp0, float) - np_.array([G.AX, 0.0, -G.ZOFF]), 1.0]
                print(f"v5: tip position from the MEASURED joints (arm model); TF TCP at the start {np_.round(tcp0, 3).tolist()}, "
                      f"on the last link at {np_.round(K[:3], 3).tolist()}")
            else:
                print("v5: tip position from TF (commanded joints), as r6_run.py")

            def tcp_meas(pp):
                return G._toR((f5(model_pulses(pp)) @ K)[:3])

            guard = R6M.StabilityGuard(default=[0.0] * 5, limits=R6M.LIM_RAD[:4] + [(-a.j5, a.j5)], sign=1.0, tol=a.j1_tol)   # v4: tol
            print(f"v5: stall rule {a.stall_rule} (gap > {a.max_gap:.0f} pulses for {a.stall_steps if a.stall_rule == 'moving' else 8} steps"
                  + (f" and moved < {a.stall_move:.0f} in them; hard stop gap > {a.hard_gap:.0f} for 3 steps)" if a.stall_rule == "moving" else ")")
                  + f" | servo-1 arrival tolerance {a.j1_tol} rad")
            print(f"joint5 (wrist roll) limit +-{a.j5} rad")
            tgt = guard.start(list(q), (obj_pos[0], obj_pos[1]), R6M.PIVOT_XY)
            print(f"guard: servo1 will turn to {tgt:+.3f} rad ({500 + tgt * R6M.PULSE_PER_RAD:.0f} pulses), then lock")
            os.makedirs(os.path.dirname(os.path.abspath(a.out)) or ".", exist_ok=True)
            f = open(a.out, "w", newline="", buffering=1); w = csv.writer(f)   # v10: line-buffered = every row goes to the file at once
            sync_stop = threading.Event()

            def _sync():                                         # v10: to the SD card once a second, outside the control loop
                while not sync_stop.wait(1.0):
                    try:
                        os.fsync(f.fileno())
                    except Exception:  # noqa: BLE001
                        return
            threading.Thread(target=_sync, daemon=True).start()
            w.writerow(["t", "dt"] + [f"meas{i}" for i in R6M.IDS] + [f"obs{i}" for i in range(35)] + [f"act{i}" for i in range(6)]
                       + [f"cmd{i}" for i in range(5)] + [f"pulse{i}" for i in range(5)] + ["phase", "held", "grip_cmd"]
                       + ["tcpm_x", "tcpm_y", "tcpm_z", "tcptf_x", "tcptf_y", "tcptf_z"])   # v5
            last_act = np_.zeros(6, np_.float32); prev_q = q.copy(); prev_jaw = 0.0
            dq_f = np_.zeros(7); last_pulses = np_.array(p[:5], float); sent = np_.array(p[:5], float)
            grip_cmd = a.open_pulse; grip_votes = 0; close_cnt = 0; z_close = None
            gh = []; lifted = False; lift_said = False          # v7: gripper readings (settled test); our lift done; shadow note printed
            pin_n = 0                                            # v9: steps in a row with a clamped command
            print(f"v9: on a stall: {'KEEP RUNNING, command of servos 2-4 held within %.0f pulses of the measured position' % a.lead if a.on_stall == 'clamp' else 'abort (v8 rules)'}")
            print(f"v7: lift = {'OURS after the close: elbow %+.0f, wrist %+.0f pulses over %.1f s' % (a.lift_elbow, a.lift_wrist, a.lift_s) if a.lift == 'ours' else 'r6 (policy)'}"
                  + (f" | v8: then {'HOME (boot pose) at %.0f pulses/s' % a.home_speed if a.after_lift == 'home' else 'hold'}" if a.lift == "ours" else ""))
            miss = 0; off = np_.zeros(5); n = 0; t_prev = time.time(); t_start = t_prev; rates = []
            hard = np_.zeros(5); mh = []                        # v4: steps above the hard gap; measured pulses of the last 9 steps
            try:
                while time.time() - t_start < a.episode_s and guard.phase != guard.DONE:
                    rclpy.spin_once(self, timeout_sec=0.001)
                    now = time.time(); dt = min(0.1, max(0.015, now - t_prev)); t_prev = now
                    temp_step = n > 0 and n % 90 == 0
                    pos, tmp = self.read(temp=temp_step)
                    if any(v is None for v in pos):
                        miss += 1
                        pos = [pv if v is None else v for v, pv in zip(pos, list(last_pulses) + [grip_cmd])]
                        if miss >= 6:
                            print("ABORT: servo reads missing 6 steps in a row"); break
                    else:
                        miss = 0
                    last_pulses = np_.array(pos[:5], float)
                    if temp_step and any(t is not None and t > a.temp_max for t in tmp):
                        print("ABORT: servo too hot", tmp); break
                    gap = np_.abs(sent - last_pulses)
                    off = np_.where(gap > a.max_gap, off + 1, 0)
                    hard = np_.where(gap > a.hard_gap, hard + 1, 0)
                    mh.append(last_pulses.copy()); del mh[:-(a.stall_steps + 1)]
                    closing = a.lift == "ours" and grip_cmd == a.close_pulse   # v7: arm command frozen for the close, our lift is next
                    if closing:
                        off[:] = 0; hard[:] = 0
                    if a.live and a.on_stall == "abort" and a.stall_rule == "sy" and off.max() >= 8:   # SY's rule (v3). shadow: the arm does not follow, so no gap check
                        print(f"ABORT: servo {int(off.argmax()) + 1} is >{a.max_gap} pulses from its command for 8 steps"); break
                    if a.live and a.on_stall == "abort" and a.stall_rule == "moving":   # v4: behind AND not moving = stalled; far behind = hard stop
                        moved = np_.abs(last_pulses - mh[0]) if len(mh) >= a.stall_steps + 1 else np_.full(5, 1e9)
                        st = (off >= a.stall_steps) & (moved < a.stall_move)
                        if st.any():
                            k = int(st.argmax())
                            print(f"ABORT (stalled): servo {k + 1} is {gap[k]:.0f} pulses from its command (> {a.max_gap:.0f} for {a.stall_steps} steps) and "
                                  f"moved {moved[k]:.0f} pulses in them | measured {last_pulses.round().astype(int).tolist()} "
                                  f"commanded {sent.round().astype(int).tolist()}"); break
                        if hard.max() >= 3:
                            k = int(hard.argmax())
                            print(f"ABORT (hard gap): servo {k + 1} is {gap[k]:.0f} pulses from its command (> {a.hard_gap:.0f} for 3 steps) | "
                                  f"measured {last_pulses.round().astype(int).tolist()} commanded {sent.round().astype(int).tolist()}"); break
                    # ---------------- v7: our lift after r6's close ----------------
                    gh.append(float(pos[5])); del gh[:-6]
                    settled = len(gh) >= 6 and abs(gh[-1] - gh[0]) <= 2.0 and gh[-1] > a.open_pulse + 30
                    if a.lift == "ours" and ((close_cnt >= a.lift_after and settled) or close_cnt >= 40):
                        if not a.live:
                            if not lift_said:
                                print(f"shadow: our lift would start here (step {n}, gripper reads {pos[5]:.0f})"); lift_said = True
                        else:
                            start = [float(v) for v in last_pulses]
                            tgt = list(start)
                            tgt[2] = min(R6M.LIMITS[2][1], max(R6M.LIMITS[2][0], start[2] + a.lift_elbow))
                            tgt[3] = min(R6M.LIMITS[3][1], max(R6M.LIMITS[3][0], start[3] + a.lift_wrist))
                            print(f"LIFT (ours) at step {n}: gripper reads {pos[5]:.0f} (command {grip_cmd:.0f}) | from measured "
                                  f"{[round(v) for v in start]} to {[round(v) for v in tgt]} over {a.lift_s:.1f} s")
                            self.send(tgt, None, a.lift_s)
                            t_l = time.time(); pl = None
                            while time.time() - t_l < a.lift_s + 0.6:
                                self.wait(0.1)
                                pl, _ = self.read()
                                if all(v is not None for v in pl):
                                    w.writerow([f"{time.time() - t_start:.3f}", ""] + [f"{v:.1f}" for v in pl] + [""] * 46
                                               + [f"{v:.1f}" for v in tgt] + ["lift", "", int(grip_cmd)] + [""] * 6)
                            pe, _ = self.read_retry()
                            if pe is not None:
                                z0 = float(G.tip_pos(model_pulses(start))[2]); z1 = float(G.tip_pos(model_pulses(pe[:5]))[2])
                                print(f"LIFT done: measured {[round(v) for v in pe]} | measured - target "
                                      f"{[round(pe[i] - tgt[i]) for i in range(5)]} | fingertips rose {100 * (z1 - z0):.1f} cm (arm model)")
                            else:
                                print("LIFT done: servo read failed, no read-back")
                            lifted = True
                            # ---------------- v8: home (boot pose) with the cube, one slow watched move ----------------
                            if a.after_lift == "home" and pe is not None:
                                home = [float(v) for v in CL.BOOT]
                                h0 = np_.array(pe[:5], float); hd = np_.array(home) - h0
                                T = max(2.0, float(np_.abs(hd).max()) / a.home_speed)
                                print(f"HOME: from measured {[round(v) for v in h0]} to {[round(v) for v in home]} over {T:.1f} s, gripper stays closed")
                                self.send(home, None, T)
                                t_h = time.time(); behind = 0; stop_why = None; k_read = 0
                                while time.time() - t_h < T + 1.0:
                                    self.wait(0.1)
                                    k_read += 1
                                    ph, th = self.read(temp=(k_read % 10 == 0))
                                    if any(v is None for v in ph):
                                        continue
                                    frac_t = min(1.0, (time.time() - t_h) / T)
                                    lag = np_.abs(h0 + hd * frac_t - np_.array(ph[:5], float))
                                    w.writerow([f"{time.time() - t_start:.3f}", ""] + [f"{v:.1f}" for v in ph] + [""] * 46
                                               + [f"{v:.1f}" for v in home] + ["home", "", int(grip_cmd)] + [""] * 6)
                                    behind = behind + 1 if lag.max() > a.home_gap else 0
                                    if behind >= 10:
                                        stop_why = (f"servo {int(lag.argmax()) + 1} is {lag.max():.0f} pulses behind the move "
                                                    f"(> {a.home_gap:.0f} for 10 reads)"); break
                                    if any(t is not None and t > a.temp_max for t in th):
                                        stop_why = f"servo too hot {th}"; break
                                pf, _ = self.read_retry()
                                if stop_why is not None:
                                    if pf is not None:
                                        self.send([float(v) for v in pf[:5]], None, 0.3)
                                    print(f"HOME stopped: {stop_why} | arm told to hold its measured pose {None if pf is None else [round(v) for v in pf]}")
                                elif pf is not None:
                                    print(f"HOME done: measured {[round(v) for v in pf]} | measured - home {[round(pf[i] - home[i]) for i in range(5)]} "
                                          f"| gripper reads {pf[5]:.0f} (command {grip_cmd:.0f})")
                                else:
                                    print("HOME done: servo read failed, no read-back")
                            break
                    q = np_.array([self.sign[i] * (pos[i] - 500.0) / R6M.PULSE_PER_RAD for i in range(5)])
                    frac = float(np_.clip((pos[5] - a.open_pulse) / max(1.0, a.close_pulse - a.open_pulse), 0, 1))   # [U] linear jaw map
                    jaw = np_.array([frac * R6M.JAW_TRAVEL, -frac * R6M.JAW_TRAVEL])
                    dq = np_.concatenate([(q - prev_q) / dt, [(frac * R6M.JAW_TRAVEL - prev_jaw) / dt, -(frac * R6M.JAW_TRAVEL - prev_jaw) / dt]])
                    dq_f = 0.5 * dq_f + 0.5 * dq
                    prev_q, prev_jaw = q.copy(), frac * R6M.JAW_TRAVEL
                    tcp_tf = None
                    try:
                        tcp_tf = self.tcp()
                    except Exception as e:  # noqa: BLE001
                        if K is None:
                            print("TF:", e); continue
                    tcp = tcp_meas(pos[:5]) if K is not None else tcp_tf      # v5: measured joints (K) or TF
                    obs = R6M.build_obs(q, jaw, dq_f[:5], dq_f[5:], last_act, obj_pos, tcp, desc, lying)
                    act = self.sess.run(None, {self.inp: obs[None, :]})[0][0].astype(np_.float32)
                    want = [0.5 * float(act[i]) for i in range(5)]
                    if grip_cmd == a.close_pulse:
                        close_cnt += 1
                    else:
                        close_cnt = 0
                    if close_cnt >= 10 and z_close is None:
                        z_close = float(tcp[2])
                    held = z_close is not None and close_cnt >= 10 and float(tcp[2]) - z_close >= a.held_dz
                    cmd = guard.step(want, list(q), held, dt)
                    pulses = np_.array([min(R6M.LIMITS[i][1], max(R6M.LIMITS[i][0], 500.0 + self.sign[i] * cmd[i] * R6M.PULSE_PER_RAD)) for i in range(5)])
                    want_close = bool(act[5] < 0)
                    grip_votes = grip_votes + 1 if (want_close == (grip_cmd == a.close_pulse)) is False else 0
                    g_send = None
                    if grip_votes >= 3:
                        grip_cmd = a.close_pulse if want_close else a.open_pulse; g_send = grip_cmd; grip_votes = 0
                    if a.live and a.on_stall == "clamp":                 # v9: no abort; the command may lead the measured servo by at most a.lead
                        pinned = []
                        for i in (1, 2, 3):
                            c = min(last_pulses[i] + a.lead, max(last_pulses[i] - a.lead, pulses[i]))
                            if abs(c - pulses[i]) > 0.5:
                                pinned.append(i + 1)
                                pulses[i] = c
                                guard.cmd[i] = self.sign[i] * (c - 500.0) / R6M.PULSE_PER_RAD   # the guard continues from the clamped command
                        pin_n = pin_n + 1 if pinned else 0
                        if pinned and pin_n % 30 == 1:
                            print(f"pinned: servo {pinned} command held {a.lead:.0f} pulses from the measured position "
                                  f"(measured {last_pulses.round().astype(int).tolist()})")
                    if a.lift == "ours" and grip_cmd == a.close_pulse:   # v7: hold the arm where its command is while the gripper closes
                        pulses = sent.copy()
                    self.send(pulses, g_send, a.send_dur)
                    sent = pulses; last_act = act
                    w.writerow([f"{now - t_start:.3f}", f"{dt:.4f}"] + [f"{v:.1f}" for v in pos] + [f"{v:.5f}" for v in obs] + [f"{v:.4f}" for v in act]
                               + [f"{v:.4f}" for v in cmd] + [f"{v:.1f}" for v in pulses] + [guard.phase, int(held), int(grip_cmd)]
                               + [f"{v:.4f}" for v in tcp] + ([f"{v:.4f}" for v in tcp_tf] if tcp_tf is not None else ["", "", ""]))
                    n += 1; rates.append(dt)
                    if n % 30 == 0:
                        print(f"step {n} t={now - t_start:.1f}s rate {1 / np_.mean(rates[-30:]):.1f} Hz phase {guard.phase} held {int(held)} "
                              f"pulses {np_.round(pulses).astype(int).tolist()} grip {'close' if grip_cmd == a.close_pulse else 'open'}"
                              + (f" | tip->cube {np_.round(obj_pos - tcp, 3).tolist()}"
                                 + (f", TF tip is {100 * float(np_.linalg.norm(tcp_tf - tcp)):.1f} cm from it" if tcp_tf is not None and K is not None else "")))
            except KeyboardInterrupt:
                print("Ctrl+C")
            finally:
                sync_stop.set()
                f.close()
                p, _ = self.read_retry()
                if a.live and lifted:
                    print("hold: arm keeps its last command; gripper unchanged (closed)")   # v7: no re-command, the elbow sits ~10 under its command
                elif a.live and p is not None:
                    self.send([float(v) for v in p[:5]], None, 0.3)          # hold the last measured pose
                    print("hold: arm told to stay at its measured pose; gripper unchanged")
                print(f"done: {n} steps, mean rate {1 / np_.mean(rates):.1f} Hz" if rates else "done: 0 steps", f"| log {a.out}")

    ra = r6_args(a)
    print("r6: %s | onnx %s | log %s" % ("LIVE" if ra.live else "SHADOW (nothing is sent)", ra.onnx, ra.out), flush=True)
    if CL.SignalHandlerOptions is not None:                     # Ctrl+C -> KeyboardInterrupt with ROS still up, so the hold command gets out
        rclpy.init(signal_handler_options=CL.SignalHandlerOptions.NO)
    else:
        rclpy.init()
    node = R6Ours(ra)
    try:
        ox, oy = det["pos"][0] + a.obj_offset[0], det["pos"][1] + a.obj_offset[1]        # v6: --obj-offset
        print("v6: cube from the camera (%.3f, %+.3f) + offset (%+.3f, %+.3f) -> to the policy (%.3f, %+.3f) | wrist-roll limit +-%.2f rad" % (
            det["pos"][0], det["pos"][1], a.obj_offset[0], a.obj_offset[1], ox, oy, a.j5), flush=True)
        node.control((ox, oy))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


def run_policy(a, det, cz, log):
    if a.onnx is None:                                       # fix 2026-11-25: no --onnx -> nothing to run (was a TypeError)
        print("HANDOFF: no --onnx given: policy not run. Cube for policy_node: object_xyz:=[%.4f,%.4f,%.4f]" % (
            det["pos"][0], det["pos"][1], cz), flush=True)
        return 0
    x, y = det["pos"][0], det["pos"][1]
    w, h = float(det.get("width", 0.03)), float(det.get("height", 0.03))
    ln = float(det.get("length", w))
    if a.cube_size > 0:                                      # fix 2026-11-25: the steep aimed look read the 30 mm cube as 28 x 15 x 30 mm
        print("HANDOFF: camera size %.3f x %.3f x %.3f m -> using --cube-size %.3f m" % (ln, w, h, a.cube_size), flush=True)
        ln = w = h = a.cube_size
    cmd = [sys.executable, os.path.abspath(a.policy_node), "--ros-args", "-p", "onnx:=%s" % os.path.expanduser(a.onnx),
           "-p", "object_source:=param", "-p", "object_xyz:=[%.4f,%.4f,%.4f]" % (x, y, cz),
           "-p", "object_size:=[%.4f,%.4f,%.4f]" % (ln, w, h), "-p", "shadow:=%s" % ("false" if a.policy == "live" else "true")]
    if a.real:
        cmd += ["-p", "joint_source:=%s" % a.joint_source, "-p", "signs:=[%s]" % ",".join("%.1f" % s for s in a.signs),
                "-p", "close_pulse:=%.1f" % CL.REAL_GRIP_CLOSE]
    else:
        cmd += ["-p", "use_sim_time:=true", "-p", "joint_topic:=%s" % a.joint_topic]
    print("HANDOFF:", " ".join(cmd), flush=True)
    log("HANDOFF", " ".join(cmd))
    if a.policy == "none":
        return 0
    env = dict(os.environ)
    env["PYTHONPATH"] = os.pathsep.join([os.path.abspath(ROBOT_HOME), os.path.dirname(os.path.abspath(a.policy_node)),
                                         env.get("PYTHONPATH", "")])
    return subprocess.call(cmd, env=env)


def main():
    ap = argparse.ArgumentParser(description="EC601: find a close cube, place it in the policy's range, run the grasp policy")
    ap.add_argument("--real", action="store_true", help="real robot (wall clock); asks for YES")
    ap.add_argument("--no-drive", action="store_true", help="never move the wheels (report and stop if the cube is out of range)")
    ap.add_argument("--full-scan", action="store_true", help="scan every pose and take the nearest cube (default: stop at the first)")
    ap.add_argument("--colors", nargs="+", default=["red", "green", "blue"])
    ap.add_argument("--onnx", default=None, help="policy.onnx; without it the policy is not run (the command is printed)")
    ap.add_argument("--policy", choices=["none", "shadow", "live"], default="shadow",
                    help="hand-over: none = print the command, shadow = policy_node computes but sends nothing (default), live")
    ap.add_argument("--policy-node", default=POLICY_NODE)
    ap.add_argument("--runner", choices=["r6", "policy_node"], default="r6",
                    help="v2: r6 = SY's r6_run.py --obj x y (default); policy_node = ft5 through policy_node.py (find_near_cube.py)")
    ap.add_argument("--r6-run", default=R6_RUN)
    ap.add_argument("--near-max", type=float, default=None, help="v10: m, detections farther than this from base_link do not end the scan (0.32)")
    ap.add_argument("--z-tol", type=float, default=None, help="v10: m, accepted difference of a detection's centre height from a floor cube's (0.018)")
    ap.add_argument("--on-stall", choices=["clamp", "abort"], default="clamp",
                    help="v9, r6 live: clamp = never abort on a stall; keep the command of servos 2-4 within --lead pulses of the measured "
                         "position (default); abort = v8's stall rule and hard gap")
    ap.add_argument("--lead", type=float, default=70.0, help="v9: pulses the command may lead the measured position with --on-stall clamp")
    ap.add_argument("--start", choices=["straight-up", "waypoint"], default="straight-up",
                    help="v8, r6 live: straight-up = all 500 first, as r6_run.py and r6's training (default); waypoint = go straight to "
                         "--start-pose on r6's own path and start r6 there (UNTESTED)")
    ap.add_argument("--start-pose", type=float, nargs=3, default=[445.0, 405.0, 250.0], metavar=("S2", "S3", "S4"),
                    help="v8: waypoint pulses for the shoulder, elbow and wrist (servo 1 = the cube's bearing, servo 5 = 500)")
    ap.add_argument("--start-s", type=float, default=2.5, help="v8: seconds for the move to the waypoint")
    ap.add_argument("--after-lift", choices=["home", "hold"], default="home",
                    help="v8, after our lift: home = slow watched move to the boot pose with the gripper closed (default); hold = stay (v7)")
    ap.add_argument("--home-speed", type=float, default=40.0, help="v8: pulses/s of the home move (jog.py's go speed)")
    ap.add_argument("--home-gap", type=float, default=70.0, help="v8: pulses behind the move (for 10 reads) that stop the home move (choice)")
    ap.add_argument("--lift", choices=["ours", "policy"], default="ours",
                    help="v7, r6 live: ours = after r6's close, one elbow-led lift from the measured pose (default); policy = r6 lifts (v6)")
    ap.add_argument("--lift-elbow", type=float, default=120.0, help="v7: pulses added to the measured elbow (servo 3) for our lift")
    ap.add_argument("--lift-wrist", type=float, default=-60.0, help="v7: pulses added to the measured wrist (servo 4) for our lift")
    ap.add_argument("--lift-s", type=float, default=2.5, help="v7: seconds for our lift move")
    ap.add_argument("--lift-after", type=int, default=10, help="v7: steps the close command must have held before our lift")
    ap.add_argument("--j5", type=float, default=0.5, help="v6, r6: wrist-roll limit rad (SY: 0.5; 0 = jaws straight, servo 5 stays at 500)")
    ap.add_argument("--obj-offset", type=float, nargs=2, default=[0.0, 0.0], metavar=("DX", "DY"),
                    help="v6, r6: m, added to the camera's cube position (base_link x forward, y left) before the policy gets it")
    ap.add_argument("--tcp", choices=["measured", "tf"], default="measured",
                    help="v5, r6: gripper-tip position for the policy from the MEASURED joints (arm model, default) or from TF (commanded joints, v4)")
    ap.add_argument("--stall-steps", type=int, default=16, help="v5: steps of the 'behind and not moving' stall test (v4: 8)")
    ap.add_argument("--stall-rule", choices=["moving", "sy"], default="moving",
                    help="v4, r6 live: moving = stop when behind AND not moving, + hard gap (default); sy = r6_run.py's rule (behind for 8 steps)")
    ap.add_argument("--max-gap", type=float, default=25.0, help="v4: pulses between command and measurement that count as 'behind' (SY: 25)")
    ap.add_argument("--stall-move", type=float, default=3.0, help="v4: pulses; moved less than this over the 8 steps = not moving (choice)")
    ap.add_argument("--hard-gap", type=float, default=80.0, help="v4: pulses; further than this from the command for 3 steps = stop (choice; "
                    "normal lag at full speed was ~44 on 2026-11-25)")
    ap.add_argument("--j1-tol", type=float, default=0.025, help="v4: rad, servo-1 'arrived' tolerance of the guard (SY: 0.01; servo 1 sat 4 "
                    "pulses = 0.017 rad off on 2026-11-25)")
    ap.add_argument("--obj-x", type=float, default=None, help="v2: m, centre of the policy box in base_link x (r6: 0.1975, policy_node: 0.20)")
    ap.add_argument("--tol-x", type=float, default=None, help="v2: m, half length of the box in x (r6: 0.0275, policy_node: 0.025)")
    ap.add_argument("--tol-y", type=float, default=None, help="v2: m, |y| limit (r6: 0.05, policy_node: 0.04)")
    ap.add_argument("--cube-size", type=float, default=0.03,
                    help="m, object size given to the policy (length = width = height). Default 0.03 = the kit cubes; 0 = use the "
                         "camera's estimate (read 28 x 15 x 30 mm for a 30 mm cube on 2026-11-25)")
    ap.add_argument("--joint-source", default="service", help="real robot: service (measured servo read) or topic")
    ap.add_argument("--joint-topic", default="/joint_states", help="sim: measured joint states topic for policy_node")
    ap.add_argument("--signs", type=float, nargs=5, default=[1.0, 1.0, 1.0, 1.0, -1.0],
                    help="real robot joint signs for policy_node. Default: wrist roll -1 (seen 2026-11-22, RESULTS_2026-11-22.md "
                         "finding 4); joints 1-4 +1 (UNVERIFIED joint by joint)")
    a = ap.parse_args()
    global OBJ_X, TOL_X, TOL_Y
    if a.near_max is not None or a.z_tol is not None:               # v10
        set_scan_limits(a.near_max, a.z_tol)
    if max(abs(a.obj_offset[0]), abs(a.obj_offset[1])) > 0.05:      # v6: a correction, not a new target
        sys.exit("--obj-offset is limited to +-0.05 m per axis")
    if not (0 <= a.lift_elbow <= 200 and -150 <= a.lift_wrist <= 150 and 1.0 <= a.lift_s <= 6.0):   # v7
        sys.exit("--lift-elbow 0..200, --lift-wrist -150..150 pulses, --lift-s 1..6 s")
    if not 30.0 <= a.lead <= 120.0:                                         # v9
        sys.exit("--lead must be between 30 and 120 pulses")
    if not 1.5 <= a.start_s <= 6.0:                                         # v8
        sys.exit("--start-s must be between 1.5 and 6 s")
    if not (20.0 <= a.home_speed <= 100.0 and 30.0 <= a.home_gap <= 150.0):   # v8
        sys.exit("--home-speed 20..100 pulses/s, --home-gap 30..150 pulses")
    if not 0.0 <= a.j5 <= 0.8:                                      # v6: r6_run.py's joint-5 range is +-0.8 rad
        sys.exit("--j5 must be between 0 and 0.8 rad")
    if a.runner == "r6":
        OBJ_X, TOL_X, TOL_Y = R6_BOX
        if not os.path.isfile(os.path.expanduser(a.r6_run)):
            sys.exit("r6_run.py not found at %s (--r6-run)" % a.r6_run)
    elif a.onnx is None:
        a.policy = "none"
    OBJ_X = a.obj_x if a.obj_x is not None else OBJ_X
    TOL_X = a.tol_x if a.tol_x is not None else TOL_X
    TOL_Y = a.tol_y if a.tol_y is not None else TOL_Y
    print("v10: runner %s | policy box x %.4f +- %.4f, |y| <= %.3f m | hand-over %s" % (a.runner, OBJ_X, TOL_X, TOL_Y, a.policy))
    if a.real:
        print("--real: the ARM moves%s. Robot clear, one person at the switch." % ("" if a.no_drive else " and the WHEELS move"))
        if input("type YES to continue: ").strip() != "YES":
            return
        S.USE_SIM_TIME = False
        CL.REAL = True                                    # drive_to5 speed floor (v5)
        CL.GRIP_OPEN = PK.GRIP_OPEN = CL.REAL_GRIP_OPEN   # 201: the real open stop (team range 200-700)
    if a.policy == "live":
        if not a.real and input("policy LIVE in sim: type GO: ").strip() != "GO":
            return
        if a.real and input("the policy will run LIVE and move the arm by itself: type GRAB to allow it: ").strip() != "GRAB":
            a.policy = "shadow"
            print("policy stays in SHADOW mode")
    if CL.SignalHandlerOptions is not None:
        rclpy.init(signal_handler_options=CL.SignalHandlerOptions.NO)
    else:
        rclpy.init()
    n = Finder(a.colors)
    ex = SingleThreadedExecutor(); ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    stamp = time.strftime("%H%M%S")
    logf = open(os.path.join(HERE, "find_near_cube_v10_%s.csv" % stamp), "w", newline="")
    log = csv.writer(logf)
    log.writerow(["t", "state", "odom_x", "odom_y", "odom_yaw_deg", "note"])

    def mark(state, note=""):
        x, y = n.pos or (float("nan"), float("nan"))
        log.writerow([round(n.now(), 2), state, round(x, 3), round(y, 3), round(math.degrees(n.yaw or 0.0), 1), note])
        logf.flush()
        print("[%-8s] %s" % (state, note), flush=True)

    det = cz = None
    try:
        t0 = time.monotonic()
        while (n.yaw is None or n.cinfo is None or (S.USE_SIM_TIME and n.now() == 0)) and time.monotonic() - t0 < 15:
            time.sleep(0.1)
        if n.yaw is None or n.cinfo is None:
            mark("FAIL", "no odometry or camera info after 15 s"); return
        f = scan(n, mark, a.full_scan)
        if f is None:
            mark("FAIL", "no cube found around the robot"); return
        color, cube_o, cz, _ = f
        for k in range(MAX_FIX + 1):
            c = confirm(n, mark, color, cube_o, cz, not a.no_drive)
            if c is None:
                mark("FAIL", "lost the %s cube" % color); return
            cube_o, cz, seen = c
            cube_R = P.to_robot(n, cube_o)
            if in_box(cube_R):
                det = seen
                mark("CONFIRM", "inside the policy box (x %.3f in %.3f..%.3f, |y| %.3f <= %.3f)" % (
                    cube_R[0], OBJ_X - TOL_X, OBJ_X + TOL_X, abs(cube_R[1]), TOL_Y))
                break
            if a.no_drive:
                mark("FAIL", "cube at (%.3f, %+.3f) is outside the policy box and --no-drive is set" % (cube_R[0], cube_R[1]))
                return
            if k == MAX_FIX or not position(n, mark, cube_o):
                mark("FAIL", "could not bring the cube into the policy box"); return
        if det is None:
            return
        out = dict(time=stamp, color=det["color"], pos_base_link=[float(v) for v in det["pos"][:3]],
                   width=det.get("width"), height=det.get("height"), length=det.get("length"), shape=det.get("shape"))
        with open(os.path.join(HERE, "find_near_cube_v10_%s.json" % stamp), "w") as jf:
            json.dump(out, jf, indent=1)
        mark("HANDOFF", "cube %s at %s base_link" % (det["color"], [round(v, 3) for v in out["pos_base_link"]]))
    except KeyboardInterrupt:
        mark("ABORT", "Ctrl+C")
        det = None
    finally:
        n.stop()
        logf.close()
        ex.shutdown()
        n.destroy_node()
        rclpy.try_shutdown()
    if det is not None:                                      # finder node is gone: only policy_node talks to the servos now
        if a.runner == "r6":
            run_r6(a, det)
        else:
            rc = run_policy(a, det, cz, lambda s, t: None)
            print("policy_node exit code", rc)


if __name__ == "__main__":
    main()
