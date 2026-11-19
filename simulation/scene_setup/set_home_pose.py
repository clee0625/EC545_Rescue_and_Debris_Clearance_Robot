# set_home_pose.py - make the simulated LanderPi START in the real robot's home (boot) pose (Isaac Sim, Script Editor)
#
# Real LanderPi home pose (servo pulses, what Hiwonder's init_pose sends at boot; jog.py HOME, measured 2026-11-16):
#   servo 1 500 | 2 730 | 3 130 | 4 100 | 5 500   (gripper stays open)
# Converted like landerpi_sim_bridge.py: pulse 500 = 0 rad, 1000 pulses = 240 deg  ->  deg = (pulse - 500) * 0.24
# Sets, for joint1..joint5: the angular drive TARGET and the joint's starting POSITION, so on Play the arm is already
# there (no swing from straight-up). Run with the simulation STOPPED, then File > Save: it stays the default.
# The ROS 2 bridge holds the pose it finds at start, so the arm keeps this pose until a command arrives.
#
# UNVERIFIED: that a HIGHER pulse turns each sim joint the same way as on the real robot (real: 2 shoulder up, 3 elbow up,
# 4 wrist up). Check after Play: the arm should look like the real boot pose (folded, camera looking ahead and down).
# If one joint bends the wrong way, set its SIGN to -1 and run again.

import math
import omni.usd
from pxr import UsdPhysics

HOME_PULSE = {"joint1": 500, "joint2": 730, "joint3": 130, "joint4": 100, "joint5": 500}
SIGN = {"joint1": 1, "joint2": 1, "joint3": 1, "joint4": 1, "joint5": 1}
DEG_PER_PULSE = 240.0 / 1000.0

stage = omni.usd.get_context().get_stage()
found = {}
for p in stage.Traverse():
    if p.GetName() in HOME_PULSE and p.IsA(UsdPhysics.RevoluteJoint):
        found[p.GetName()] = p
missing = sorted(set(HOME_PULSE) - set(found))
if missing:
    raise RuntimeError("revolute joints not found in the open stage: %s (is LanderPi.usd open?)" % missing)

try:
    from pxr import PhysxSchema
except ImportError:
    PhysxSchema = None

for name, prim in sorted(found.items()):
    deg = SIGN[name] * (HOME_PULSE[name] - 500) * DEG_PER_PULSE
    drive = UsdPhysics.DriveAPI.Get(prim, "angular")
    if not drive:
        drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
    (drive.GetTargetPositionAttr() or drive.CreateTargetPositionAttr()).Set(deg)
    start = "start position not set (PhysxSchema missing)"
    if PhysxSchema is not None:
        js = PhysxSchema.JointStateAPI.Apply(prim, "angular")
        (js.GetPositionAttr() or js.CreatePositionAttr()).Set(deg)
        (js.GetVelocityAttr() or js.CreateVelocityAttr()).Set(0.0)
        start = "start position set"
    print("%-7s pulse %4d -> %+7.2f deg  (%s)  %s" % (name, HOME_PULSE[name], deg, start, prim.GetPath()))
print("done - press Play and compare with the real boot pose; File > Save keeps it as the default")
