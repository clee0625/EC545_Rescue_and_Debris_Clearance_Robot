# check_wheel_contact.py - why do the wheels sink into the floor on Play? (Isaac Sim, Script Editor, run WHILE PLAYING)
#
# Prints, from the physics engine (not the USD file), each wheel's centre height and its bottom (centre - radius),
# and the height of every ground / floor collider in the stage. Compare:
#   wheel bottom ~= ground collider top, but the wheel LOOKS sunk -> the wheel's collision shape is smaller than its
#                                                                    visible mesh (robot model)
#   wheel bottom below the visible floor, ground collider lower than the visible floor -> the floor you see is not the
#                                                                    floor the robot stands on (scene)
import omni.usd
from pxr import UsdGeom, UsdPhysics
from omni.physx import get_physx_interface

WHEEL_R = 0.0325   # m, Hiwonder: wheel diameter 0.065
stage = omni.usd.get_context().get_stage()
px = get_physx_interface()
print("--- wheels (physics pose) ---")
for p in stage.Traverse():
    if p.GetName().startswith("wheel_") and p.GetName().endswith("_link") and p.HasAPI(UsdPhysics.RigidBodyAPI):
        t = px.get_rigidbody_transformation(str(p.GetPath()))
        if t and t.get("ret_val"):
            z = t["position"][2]
            print("%-24s centre z %+.4f  bottom z %+.4f" % (p.GetName(), z, z - WHEEL_R))
        else:
            print("%-24s no physics pose (is the sim playing?)" % p.GetName())
print("--- colliders that are not part of the robot (floors, ground planes, the arena) ---")
cache = UsdGeom.BBoxCache(0, [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy, UsdGeom.Tokens.guide])
for p in stage.Traverse():
    path = str(p.GetPath())
    if "rosmentor" in path or not p.HasAPI(UsdPhysics.CollisionAPI):
        continue
    if p.HasAPI(UsdPhysics.RigidBodyAPI):
        continue                                     # cubes etc.
    r = cache.ComputeWorldBound(p).ComputeAlignedRange()
    if r.IsEmpty():
        print("%-50s (no size; plane at z %+.4f?)" % (path, UsdGeom.XformCache().GetLocalToWorldTransform(p).ExtractTranslation()[2]))
    else:
        print("%-50s top z %+.4f  (bottom %+.4f)" % (path, r.GetMax()[2], r.GetMin()[2]))
floor = stage.GetPrimAtPath("/Arena/FloorPatch")
if floor.IsValid():
    r = cache.ComputeWorldBound(floor).ComputeAlignedRange()
    print("--- visible grey arena floor (no collision): top z %+.4f" % r.GetMax()[2])
