"""Stage Plan B in a stopped Isaac Sim copy of LanderPi_rescue_v4.usd.

Use runpy.run_path in Isaac Sim's Script Editor with SCENARIO set to
"far", "midway" or "clear". The script changes the current stage in memory.
"""
import math

import omni.timeline
import omni.usd
from pxr import Gf, UsdGeom, UsdPhysics

SCENARIOS = {
    "far": (1.68, (("blue_cube", 0.49), ("dark_wood_2", 0.88), ("gray_octagon", 1.24))),
    "midway": (1.03, (("blue_cube", 0.43), ("dark_wood_2", 0.64), ("gray_octagon", 1.42))),
    "clear": (0.64, ()),
}
scenario = globals().get("SCENARIO", "far")
if scenario not in SCENARIOS:
    raise ValueError(f"Unknown Plan B scene {scenario!r}")
if omni.timeline.get_timeline_interface().is_playing():
    raise RuntimeError("Stop Isaac Sim before staging Plan B")
stage = omni.usd.get_context().get_stage()
if stage is None:
    raise RuntimeError("Open LanderPi_rescue_v4.usd")
arena = stage.GetPrimAtPath("/Arena")
cow_x, blocks = SCENARIOS[scenario]
cow_path = "/Arena/RescueCow"
tape_paths = ("/Arena/Tape_left", "/Arena/Tape_right_near", "/Arena/Tape_end")
block_paths = {f"/Arena/Obj_main_{name}": x for name, x in blocks}
keep = {cow_path, *tape_paths, *block_paths}
if not arena or any(not stage.GetPrimAtPath(path) for path in keep):
    raise RuntimeError("Reopen an unmodified LanderPi_rescue_v4.usd before staging a scenario")

base = next(p for p in stage.Traverse() if p.GetName() == "base_link" and p.HasAPI(UsdPhysics.RigidBodyAPI))
transform = UsdGeom.XformCache().GetLocalToWorldTransform(base)
start = transform.ExtractTranslation()
direction = transform.TransformDir(Gf.Vec3d(1, 0, 0))
yaw = math.atan2(direction[1], direction[0])


def ops(path):
    return {op.GetOpType(): op for op in UsdGeom.Xformable(stage.GetPrimAtPath(path)).GetOrderedXformOps()}


def position(path, x, y, heading=0.0, size=None):
    transform_ops = ops(path)
    translate = transform_ops[UsdGeom.XformOp.TypeTranslate]
    c, s = math.cos(yaw), math.sin(yaw)
    translate.Set(Gf.Vec3d(start[0] + c * x - s * y, start[1] + s * x + c * y, translate.Get()[2]))
    transform_ops[UsdGeom.XformOp.TypeRotateZ].Set(math.degrees(yaw) + heading)
    if size is not None:
        transform_ops[UsdGeom.XformOp.TypeScale].Set(Gf.Vec3f(*size))


for child in list(arena.GetChildren()):
    path = str(child.GetPath())
    if (child.GetName().startswith(("Tape_", "Obj_")) and path not in keep):
        stage.RemovePrim(path)

position(tape_paths[0], 0.975, 0.185, size=(1.95, 0.024, 0.0004))
position(tape_paths[1], 0.975, -0.185, size=(1.95, 0.024, 0.0004))
position(tape_paths[2], 1.95, 0, 90.0, size=(0.394, 0.024, 0.0004))
position(cow_path, cow_x, 0)
for path, x in block_paths.items():
    position(path, x, 0)
print(f"Plan B {scenario} staged: cow at {cow_x:.2f} m, {len(block_paths)} debris objects")
