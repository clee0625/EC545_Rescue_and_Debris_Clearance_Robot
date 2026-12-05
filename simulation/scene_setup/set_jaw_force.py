# set_jaw_force.py - make the simulated gripper hold harder (Isaac Sim, Script Editor, simulation STOPPED)
#
# Why (2026-12-04, clear_lane_v7 in the sim): a 40 mm wooden block (38 g) slipped out of the jaws when the arm swung
# to the gather spot, twice, with the grasp at the right height the second time. The jaws push with at most
# drive:linear:physics:maxForce = 2.0 N each (LanderPi.usd), set when the debris was 20 g kit cubes.
# The real gripper servo pushes far harder than that (it carried a 60 g egg), so 2 N makes the sim weaker than the robot.
# This sets the limit of every jaw joint to FORCE and prints the old values. Nothing else is changed.
# Afterwards: File > Save to keep it. To go back: set FORCE = 2.0 and run again.
import omni.usd

FORCE = 6.0          # N per jaw (choice: 3 x the old limit; raise or lower it from what the next run shows)

stage = omni.usd.get_context().get_stage()
n = 0
for p in stage.TraverseAll():
    if p.GetName() in ("left_jaw_joint", "right_jaw_joint"):
        a = p.GetAttribute("drive:linear:physics:maxForce")
        if a and a.IsValid() and a.Get() is not None:
            print("%s: maxForce %.2f -> %.2f N" % (p.GetPath(), a.Get(), FORCE))
            a.Set(FORCE)
            n += 1
print("jaw joints changed: %d%s" % (n, "" if n else "  (none found - is the LanderPi scene open?)"))
