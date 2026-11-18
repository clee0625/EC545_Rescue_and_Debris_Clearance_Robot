# fix_gripper_joints.py - replace the LanderPi gripper's imported MIMIC joints with plain joints (Isaac Sim 6.1, Script Editor)
#
# Why: the URDF imports the levers and jaws as Newton mimic joints of gripper_base_joint (the servo horn).
# Tested 2026-10-29: with those mimic joints active the horn cannot turn (it locks; a strong horn drive spins the
# whole wrist instead). With the two lever joints removed the horn reaches its target (-45 deg) exactly.
#
# What it does (only for the 4 follower joints; gripper_base_joint is left as it is):
#   - creates a copy of each joint under <robot>/Physics/gripper_fix/ with the SAME NAME, bodies, frames, axis,
#     limits, drive and velocity limit - but WITHOUT the mimic (NewtonMimicAPI, newton:mimic* are not copied)
#   - deactivates the original joint (deactivated prims are not simulated; nothing is deleted)
# The ROS bridge then commands all 5 gripper joints with the URDF formulas:
#   levers = -1.5 * q,   left_jaw = -0.0115995 * q,   right_jaw = +0.0115995 * q,   q = gripper_base_joint
#
# How to run (simulation STOPPED):
#   1st run: APPLY = False -> preview only, changes nothing
#   2nd run: APPLY = True  -> builds the replacement joints and deactivates the originals
#   UNDO = True            -> removes <robot>/Physics/gripper_fix and re-activates the originals
#                             (also removes the gripper collision filters below)
# Then press Play and check; File > Save only when it works.
#
# Part 2 - gripper collision filter (FILTER = True):
# Tested 2026-10-29: with self-collisions ON the jaws stay at 0 (blocked by the levers / horn / housing) and the
# levers pushing on them spin the wrist; with self-collisions OFF every gripper joint reaches its target exactly.
# So: self-collisions stay ON for the robot, and only the gripper's own parts are filtered against each other
# (all pairs except jaw vs jaw). The jaws still collide with objects and the arm still collides with the chassis.
# Direction found in the same test: q = 0 -> jaws OPEN (rest pose), q = -1.638 -> jaws CLOSED.

import omni.usd
from pxr import Sdf, UsdGeom, UsdPhysics, PhysxSchema

APPLY = False
UNDO = False
FILTER = False           # True: add the gripper collision filters and turn self-collisions ON
GRIPPER_BODIES = ["link5", "gripper_link", "gripper_base_link", "gripper_left_link", "gripper_right_link",
                  "guide_rod_link", "left_jaw_link", "right_jaw_link"]
KEEP_COLLIDING = {("left_jaw_link", "right_jaw_link")}    # a closed gripper must not pass through itself
FOLLOWERS = ["gripper_left_join", "gripper_right_joint", "left_jaw_joint", "right_jaw_joint"]
COPY_PREFIXES = ("physics:", "drive:", "physxJoint:", "newton:velocityLimit")
SKIP_PREFIXES = ("newton:mimic", "physics:body")       # bodies are relationships, copied separately

stage = omni.usd.get_context().get_stage()
robot = stage.GetDefaultPrim()
phys = robot.GetPath().AppendChild("Physics")
fix_path = phys.AppendChild("gripper_fix")


def original(name):
    p = stage.GetPrimAtPath(phys.AppendChild(name))      # direct path: also finds it when it is already deactivated
    assert p.IsValid(), "joint not found: %s" % phys.AppendChild(name)
    return p


def describe(p):
    kind = "linear" if p.GetTypeName() == "PhysicsPrismaticJoint" else "angular"
    g = lambda a: p.GetAttribute(a).Get() if p.GetAttribute(a) else "-"
    rel = lambda r: [str(t) for t in p.GetRelationship(r).GetTargets()] if p.GetRelationship(r) else []
    return ("%s | active %s | axis %s | limits %s..%s | drive stiff %s damp %s maxF %s | velLimit %s | mimic -> %s\n"
            "      body0 %s\n      body1 %s" % (
                p.GetTypeName(), p.IsActive(), g("physics:axis"), g("physics:lowerLimit"), g("physics:upperLimit"),
                g("drive:%s:physics:stiffness" % kind), g("drive:%s:physics:damping" % kind),
                g("drive:%s:physics:maxForce" % kind), g("newton:velocityLimit"), rel("newton:mimicJoint"),
                rel("physics:body0"), rel("physics:body1")))


fix_exists = stage.GetPrimAtPath(fix_path).IsValid()
print("robot:", robot.GetPath(), "| replacement scope:", fix_path, "(exists)" if fix_exists else "(not yet)")

if UNDO:
    if fix_exists:
        stage.RemovePrim(fix_path)
        print("removed", fix_path)
    for n in FOLLOWERS:
        original(n).SetActive(True)
        print("re-activated", n)
    print("UNDO done - press Play to check, File > Save to keep")

elif not APPLY:
    for n in FOLLOWERS:
        print("  %-20s %s" % (n, describe(original(n))))
    print("\nPREVIEW only - set APPLY = True to replace these 4 joints (originals are deactivated, not deleted).")

elif fix_exists:
    print("replacement joints already exist - set UNDO = True first if you want to rebuild")

else:
    UsdGeom.Scope.Define(stage, fix_path)
    for n in FOLLOWERS:
        o = original(n)
        kind = "linear" if o.GetTypeName() == "PhysicsPrismaticJoint" else "angular"
        new = stage.DefinePrim(fix_path.AppendChild(n), o.GetTypeName())      # same name -> same ROS joint name
        UsdPhysics.DriveAPI.Apply(new, kind)
        if o.HasAPI(PhysxSchema.PhysxJointAPI):
            PhysxSchema.PhysxJointAPI.Apply(new)
        if "NewtonJointAPI" in o.GetAppliedSchemas():
            new.AddAppliedSchema("NewtonJointAPI")                             # keeps newton:velocityLimit meaningful
        copied = 0
        for a in o.GetAttributes():
            k = a.GetName()
            if a.HasAuthoredValue() and k.startswith(COPY_PREFIXES) and not k.startswith(SKIP_PREFIXES):
                new.CreateAttribute(k, a.GetTypeName()).Set(a.Get())
                copied += 1
        for r in ("physics:body0", "physics:body1"):
            new.CreateRelationship(r).SetTargets(o.GetRelationship(r).GetTargets())
        o.SetActive(False)
        print("  %-20s replaced (%d attributes copied, mimic dropped), original deactivated" % (n, copied))
        print("      new:", describe(new))
    print("\nAPPLY done - press Play: the gripper should rest as before. Nothing is saved yet.")

# ---------------- Part 2: gripper collision filter ----------------
bodies = {}
for p in stage.Traverse():
    if p.GetName() in GRIPPER_BODIES and p.HasAPI(UsdPhysics.RigidBodyAPI) and p.GetName() not in bodies:
        bodies[p.GetName()] = p
missing = [n for n in GRIPPER_BODIES if n not in bodies]
pairs = [(a, b) for i, a in enumerate(GRIPPER_BODIES) for b in GRIPPER_BODIES[i + 1:]
         if a in bodies and b in bodies and (a, b) not in KEEP_COLLIDING and (b, a) not in KEEP_COLLIDING]
root = next(p for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI))
selfcol = root.GetAttribute("physxArticulation:enabledSelfCollisions")
print("\n-- gripper collision filter --  bodies found %d/%d%s | pairs %d | self-collisions now %s" % (
    len(bodies), len(GRIPPER_BODIES), (" MISSING " + str(missing)) if missing else "", len(pairs),
    selfcol.Get() if selfcol else "unset"))

if UNDO:
    removed = 0
    for a, b in pairs:
        rel = bodies[a].GetRelationship("physics:filteredPairs")
        if rel and bodies[b].GetPath() in rel.GetTargets():
            rel.RemoveTarget(bodies[b].GetPath()); removed += 1
    print("removed %d gripper filter pairs (self-collision setting left as it is)" % removed)
elif not FILTER:
    for a, b in pairs:
        print("   filter %-18s <-> %s" % (a, b))
    print("FILTER = False - set FILTER = True to add these pairs and turn self-collisions ON.")
else:
    added = 0
    for a, b in pairs:
        rel = UsdPhysics.FilteredPairsAPI.Apply(bodies[a]).CreateFilteredPairsRel()
        if bodies[b].GetPath() not in rel.GetTargets():
            rel.AddTarget(bodies[b].GetPath()); added += 1
    PhysxSchema.PhysxArticulationAPI.Apply(root).CreateEnabledSelfCollisionsAttr().Set(True)
    print("added %d filter pairs (%d already there) | self-collisions ON on %s" % (added, len(pairs) - added, root.GetPath()))
    print("Press Play and test the gripper; File > Save only when it works.")
