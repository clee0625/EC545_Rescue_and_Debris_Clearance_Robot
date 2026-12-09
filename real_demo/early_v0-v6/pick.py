#!/usr/bin/env python3
"""
pick.py - LanderPi top-down pick through Hiwonder's interfaces (same calls on sim and real robot):
  /kinematics/set_pose_target (kinematics_msgs/SetRobotPose)  -> servo pulses for a tool-point position + pitch
  /servo_controller (servo_controller_msgs/ServosPosition)     -> move servos 1-5 and the gripper (id 10)

Sequence (like Hiwonder's rgbd_function/utils/pick_and_place.py: pregrasp above, down, close, lift):
  open -> PRE (PRE_UP above the grasp point) -> GRASP -> close -> LIFT (back to PRE)
Positions are in Hiwonder's arm frame: origin on the turntable axis, z measured so the shoulder is at 0.152 m
(gaze.py: arm frame = base_link + (-0.0446, 0, +ZOFF)). Pitch + = gripper pointing down (Hiwonder examples).
Tool point = fingertips (Hiwonder link3 + tool_link). GRASP puts the tips GRASP_BELOW below the cube centre so the
pads close around its middle while staying above the table.
Gripper pulses: 150 open (Hiwonder's release value); 500 = Hiwonder's grasp value (their track_and_grab).
"""
import math, time
import rclpy
from kinematics_msgs.srv import SetRobotPose
from servo_controller_msgs.msg import ServosPosition, ServoPosition
import gaze as G

PITCH, PITCH_RANGE = 90.0, (40.0, 90.0)     # deg: as vertical as reachable (offline: GRASP 78-85, PRE 64-68 deg)
PRE_UP = 0.04                               # m above the grasp point (6 cm was out of reach at the far end)
GRASP_BELOW = 0.008                         # m, fingertips below the cube centre (cube 3 cm, table 1.5 cm below centre)
GRIP_OPEN, GRIP_CLOSE = 150, 500            # servo 10 pulses (Hiwonder release / grasp values)
T_PRE, T_DOWN, T_CLOSE, T_LIFT = 0.9, 0.6, 0.7, 0.6   # s (was 1.2, 0.8, 0.8, 0.8)
HOME = list(G.LOOK)                         # arm 'home' = look pose: camera forward, 15 deg down


class Picker:
    def __init__(self, n):
        self.n = n
        self.cli = n.create_client(SetRobotPose, "/kinematics/set_pose_target")

    def ik(self, pos, pitch=PITCH, rng=PITCH_RANGE):
        if not self.cli.wait_for_service(timeout_sec=3.0):
            print("   /kinematics/set_pose_target not available"); return None
        req = SetRobotPose.Request()
        req.position = [float(v) for v in pos]; req.pitch = float(pitch)
        req.pitch_range = [float(rng[0]), float(rng[1])]; req.resolution = 1.0
        fut = self.cli.call_async(req)
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < 3.0:
            time.sleep(0.01)                       # the node is spun by the caller's executor thread
        r = fut.result() if fut.done() else None
        return list(r.pulse) if r is not None and len(r.pulse) == 5 else None

    def send(self, pulses=None, grip=None, dur=1.0):
        m = ServosPosition(); m.duration = float(dur); m.position_unit = "pulse"
        if pulses:
            m.position = [ServoPosition(id=i + 1, position=float(p)) for i, p in enumerate(pulses)]
        if grip is not None:
            m.position.append(ServoPosition(id=10, position=float(grip)))
        self.n.servo.publish(m)
        self.n.wait(dur + 0.1)

    def pick(self, cube_R, cube_z_R=G.CUBE_Z):
        """cube centre in the robot frame (base_link). Returns True if every step had an IK solution."""
        ax = [cube_R[0] - G.AX, cube_R[1], cube_z_R + G.ZOFF]          # arm (IK) frame
        grasp = [ax[0], ax[1], ax[2] - GRASP_BELOW]
        pre = [ax[0], ax[1], grasp[2] + PRE_UP]
        p_pre, p_grasp = self.ik(pre), self.ik(grasp)
        print("   pick: cube arm frame (%.3f, %.3f, %.3f) | PRE %s | GRASP %s" % (ax[0], ax[1], ax[2], p_pre, p_grasp))
        if p_pre is None or p_grasp is None:
            print("   no IK solution - cube out of reach?"); return False
        self.send(p_pre, GRIP_OPEN, T_PRE)                               # open + above the cube
        self.send(p_grasp, None, T_DOWN)                                 # down
        self.send(None, GRIP_CLOSE, T_CLOSE)                             # close
        self.send(p_pre, None, T_LIFT)                                   # lift
        return True


# ---------------- robot tray (back plate, back_shell_black_link) ----------------
# Measured in the sim 2026-10-29: plate top 0.133 m above the floor = 0.079 m above base_link, x -0.147..+0.049 and
# y -0.043..+0.043 (arm frame); the turntable takes the front part, so the free spot is behind it.
TRAY_X_ARM = -0.10                  # m, cube centre behind the turntable axis (arm frame)
TRAY_TOP_R = 0.079                  # m, plate top above base_link
TRAY_PITCH, TRAY_RANGE = 120.0, (90.0, 160.0)   # deg: reaching back over the top (offline IK: 115-126 deg)
RELEASE_ABOVE = 0.003               # m, let go this far above resting height


def _place(self, ax_xyz, pitch, rng, label):
    tip = [ax_xyz[0], ax_xyz[1], ax_xyz[2] - GRASP_BELOW + RELEASE_ABOVE]
    pre = [tip[0], tip[1], tip[2] + PRE_UP]
    p_pre, p_put = self.ik(pre, pitch, rng), self.ik(tip, pitch, rng)
    print("   %s: cube centre arm frame (%.3f, %.3f, %.3f) | PRE %s | PUT %s" % (label, *ax_xyz, p_pre, p_put))
    if p_pre is None or p_put is None:
        print("   no IK solution"); return False
    self.send(p_pre, None, T_PRE * 1.5)                              # carry over (slower: long swing)
    self.send(p_put, None, T_DOWN)                                   # down
    self.send(None, GRIP_OPEN, T_CLOSE)                              # release
    self.send(p_pre, None, T_LIFT)                                   # up
    return True


def place_on_tray(self):
    """put the held cube on the robot's own tray, behind the turntable"""
    ok = _place(self, [TRAY_X_ARM, 0.0, TRAY_TOP_R + 0.015 + G.ZOFF], TRAY_PITCH, TRAY_RANGE, "tray")
    if ok:
        self.send(HOME, None, 0.9)                                       # home: camera looking forward
    return ok


Picker.place_on_tray = place_on_tray


TRAY_LOOK_MAX = 0.04                # m, accept a camera fix this far from the nominal tray spot (sim: slid 23 mm)


def locate_on_tray(self, P_look):
    """wrist camera at P_look (above the tray, looking down): cube centre (arm frame x, y) or None.
    The cube slides on the tray while the robot drives (measured 2026-10-29: +23 mm toward the turntable)."""
    import survey_lidar as S
    n = self.n
    t_ok = n.now() + 0.15                                            # arm settled -> fresh frames only
    while sum(1 for t, _ in n.frames if t > t_ok) < 3 and n.now() - t_ok < 2.0:
        time.sleep(0.02)
    pts = []
    for _, img in [f for f in n.frames if f[0] > t_ok][-3:]:
        b = S.blue_blob(img)
        if b:
            p = G.pixel_to_plane(b[0], b[1], n.info, P_look, z=TRAY_TOP_R + 0.03)   # blob = mostly the top face
            if p is not None:
                pts.append(p[:2])
    if not pts:
        return None
    xy = sum(pts) / len(pts)
    return [xy[0] - G.AX, xy[1]]


def pick_from_tray(self):
    """take the cube back from the tray: look first (wrist camera from the PRE pose), then grasp where it is"""
    ax = [TRAY_X_ARM, 0.0, TRAY_TOP_R + 0.015 + G.ZOFF]
    tip = [ax[0], ax[1], ax[2] - GRASP_BELOW]
    pre = [tip[0], tip[1], tip[2] + PRE_UP]
    p_look = self.ik(pre, TRAY_PITCH, TRAY_RANGE)
    if p_look is None:
        print("   no IK solution"); return False
    self.send(p_look, GRIP_OPEN, T_PRE * 1.5)
    seen = locate_on_tray(self, p_look)
    if seen is not None and math.hypot(seen[0] - ax[0], seen[1] - ax[1]) < TRAY_LOOK_MAX:
        print("   tray look: cube at arm (%.3f, %.3f) = %+.1f / %+.1f mm from the tray spot" % (
            seen[0], seen[1], 1000 * (seen[0] - ax[0]), 1000 * seen[1]))
        tip[0], tip[1] = pre[0], pre[1] = seen
    else:
        print("   tray look: %s - using the tray spot" % ("cube not seen" if seen is None else "fix %s too far off" % seen))
    p_pre, p_grasp = self.ik(pre, TRAY_PITCH, TRAY_RANGE), self.ik(tip, TRAY_PITCH, TRAY_RANGE)
    print("   tray pick: PRE %s | GRASP %s" % (p_pre, p_grasp))
    if p_pre is None or p_grasp is None:
        print("   no IK solution"); return False
    self.send(p_pre, None, T_DOWN)
    self.send(p_grasp, None, T_DOWN)
    self.send(None, GRIP_CLOSE, T_CLOSE)
    self.send(p_pre, None, T_LIFT)
    return True


def place_at(self, spot_R, z_R=G.CUBE_Z):
    """put the held cube down with its centre at spot_R (robot frame, x y) on a table top; arm home afterwards"""
    ok = _place(self, [spot_R[0] - G.AX, spot_R[1], z_R + G.ZOFF], PITCH, PITCH_RANGE, "table place")
    if ok:
        self.send(HOME, None, 0.9)
    return ok


Picker.pick_from_tray = pick_from_tray
Picker.place_at = place_at
