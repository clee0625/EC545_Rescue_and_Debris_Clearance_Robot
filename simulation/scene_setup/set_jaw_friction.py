# set_jaw_friction.py - give the simulated gripper jaws a friction value (Isaac Sim, Script Editor, simulation STOPPED)
#
# Why (2026-12-04, clear_lane_v7 r4 in the sim, log clear_lane_v7_215440): the second block left the jaws while the arm
# went home with the wheels still. Read from the scene file with pxr: the jaws' physics material
# /rosmentor/Materials/JawPad has NO friction values in it (every LanderPi USD since the URDF import, EC601 included;
# WheelRubber and Floor were given 1.0 / 0.8, JawPad never was). The USD default for a missing value is 0, and PhysX
# averages the two touching materials by default: jaws 0 + wood 0.6 / 0.5 -> 0.3 static / 0.25 sliding.
# With 2 N per jaw that holds about 1 N: enough for a 20 g kit cube at rest, thin for a 30-38 g block on a moving arm.
# (Also in that log: block 1 crept in the jaws, 39.9 -> 38.9 -> 38.0 mm between the close and the put-down.)
# This writes STATIC / DYNAMIC into JawPad and prints the old values. Nothing else is changed.
# Afterwards: File > Save to keep it. To go back: set both to 0.0 and run again.
import omni.usd
from pxr import UsdPhysics

STATIC, DYNAMIC = 0.8, 0.6   # (choice, not measured: between the wood blocks 0.6 / 0.5 and the wheel rubber 1.0 / 0.8;
                             # with the wood this averages to 0.7 / 0.55)

stage = omni.usd.get_context().get_stage()
n = 0
for p in stage.TraverseAll():
    if p.GetName() == "JawPad" and p.HasAPI(UsdPhysics.MaterialAPI):
        m = UsdPhysics.MaterialAPI(p)
        s, d = m.GetStaticFrictionAttr(), m.GetDynamicFrictionAttr()
        print("%s: static %s -> %.2f, dynamic %s -> %.2f" % (
            p.GetPath(), "%.2f" % s.Get() if s.HasAuthoredValue() else "missing", STATIC,
            "%.2f" % d.Get() if d.HasAuthoredValue() else "missing", DYNAMIC))
        m.CreateStaticFrictionAttr().Set(STATIC)
        m.CreateDynamicFrictionAttr().Set(DYNAMIC)
        n += 1
bound = [p for p in stage.TraverseAll() if "jaw" in p.GetName()
         and any("JawPad" in str(t) for t in p.GetRelationship("material:binding:physics").GetTargets())]
print("jaw materials changed: %d%s | jaw prims that use it: %d" % (n, "" if n else "  (none found - is the LanderPi scene open?)", len(bound)))
