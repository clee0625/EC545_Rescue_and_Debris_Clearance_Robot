# build_arena_v2.py - EC545 rescue arena for the 2026-12-09 demo, around the LanderPi (Isaac Sim, Script Editor)
#
# = build_arena.py's method (flat tape strips without collision, rigid-body debris, ground truth JSON) with the layout
# of CJ's diagram of 2026-12-04. build_arena.py is unchanged. Run with the simulation STOPPED and LanderPi.usd open;
# running it again replaces /Arena only (new block spots and a new small shift/turn of the whole arena).
#
#                    x  stop point (no tape): STOP_AFTER past the lane end, on the lane's centre line
#
#        |       |
#        |  main |___________________
#        |  lane    side lane      R |     R = rescue target (red standing marker, calls "HELP" on the real floor)
#        |        ___________________|     the side lane opens to the RIGHT of the main lane
#        |       |
#        |       |
#          robot
#
# Arena frame: x along the main lane (forward from its near end), y to the left, origin = lane centre at the near end.
# The side lane therefore runs toward -y. No start line and no target box are drawn (the diagram has neither).
# The "gather debris" area left of the main lane is the robot's own choice: nothing is drawn for it.
# Wooden blocks: mixed shapes and sizes (CJ: "various shapes and sizes", all graspable). The list below is a CHOICE,
# not measured blocks: every block's narrowest side is 25-40 mm so the jaws fit around it.
# Sound ("HELP", a block dropped behind the robot) is NOT simulated here.
# Ground truth (lines, opening, rescue target, stop point, blocks; world coordinates) -> arena_truth_v2.json next to
# the open stage file.
# Every value below is a choice (CJ's defaults of 2026-12-04; nothing is measured on the demo floor yet).

import json, math, os, random
import omni.usd
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade

SEED = None                  # None = new layout each run; an int repeats one
ROOT = "/Arena"              # same root as build_arena.py: running either script replaces the other's arena

LANE_LEN = 1.95              # m, main lane length (the RASTIC lane's measured length)
LANE_W = 0.40                # m, main lane width, tape centre to tape centre
SIDE_X = (1.10, 1.50)        # m along the main lane: the side lane's two lines (0.40 m wide opening)
SIDE_LEN = 0.80              # m, side lane length from the main lane's right line
STOP_AFTER = 0.30            # m past the lane end: where the robot should stop (no tape there)
RESCUE_IN = 0.12             # m, rescue marker this far inside the side lane's far end
RESCUE_SIZE = (0.06, 0.15)   # m, marker diameter and height
TAPE_W = 0.024               # m, tape width
START_BACK = 0.30            # m, robot centre this far before the lane's near end
N_MAIN, N_SIDE = 5, 5        # blocks in the main lane / in the side lane (as in the diagram)
BLOCKS = [                   # shape, size in m: box = length, width, height; cylinder = diameter, height (standing)
    ("box", (0.030, 0.030, 0.030)),
    ("box", (0.040, 0.040, 0.040)),
    ("box", (0.060, 0.030, 0.030)),
    ("box", (0.050, 0.025, 0.040)),
    ("cylinder", (0.035, 0.040)),
]
WOOD = [(0.76, 0.60, 0.42), (0.65, 0.48, 0.30), (0.85, 0.72, 0.52)]   # block colours (unpainted wood tones)
WOOD_DENSITY = 600.0         # kg/m3 -> a 30 mm cube weighs 16 g (build_arena.py's kit cube: 20 g)
BLOCK_GAP = 0.09             # m, minimum distance between block centres
EDGE_MARGIN = 0.05           # m, block centre at least this far inside the tape's inner edge
MAIN_X = (0.30, LANE_LEN - 0.10)    # m along the main lane where its blocks may lie
SIDE_S = (0.08, SIDE_LEN - 0.25)    # m into the side lane where its blocks may lie (the far end stays free for the marker)
JITTER_XY = 0.05             # m, random shift of the whole arena (the lane isn't always where expected)
JITTER_YAW = 5.0             # deg, random turn of the whole arena
YELLOW = (0.90, 0.75, 0.05)  # tape colour (the real floor has been yellow since 2026-11-22)
RESCUE_RGB = (0.85, 0.10, 0.10)
Z_TAPE = 0.0006              # m above the ground: visual layer
GROUND_Z = -0.0075           # m, ground height if no ground-plane prim is found (build_arena.py, measured 2026-11-19)

stage = omni.usd.get_context().get_stage()
rng = random.Random(SEED)
seed_used = SEED if SEED is not None else rng.randrange(1_000_000)
rng = random.Random(seed_used)

# robot pose (x, y, yaw) from base_link, as in build_arena.py
base = next(p for p in stage.Traverse() if p.GetName() == "base_link" and p.HasAPI(UsdPhysics.RigidBodyAPI))
M = UsdGeom.XformCache().GetLocalToWorldTransform(base)
rx, ry = M.ExtractTranslation()[0], M.ExtractTranslation()[1]
fwd = M.TransformDir(Gf.Vec3d(1, 0, 0))
ryaw = math.atan2(fwd[1], fwd[0])

# floor height, as in build_arena.py: top of a prim named like a ground plane, else GROUND_Z
Z0, z_src = GROUND_Z, "GROUND_Z setting"
_bb = UsdGeom.BBoxCache(0, [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.guide])
for _p in stage.Traverse():
    if "ground" in _p.GetName().lower() and not str(_p.GetPath()).startswith(ROOT) and _p.IsA(UsdGeom.Gprim):
        _r = _bb.ComputeWorldBound(_p).ComputeAlignedRange()
        _z = _r.GetMax()[2] if not _r.IsEmpty() else UsdGeom.XformCache().GetLocalToWorldTransform(_p).ExtractTranslation()[2]
        if abs(_z) < 0.1:
            Z0, z_src = _z, str(_p.GetPath())
            break
Z_TAPE = Z0 + Z_TAPE

# arena origin: START_BACK ahead of the robot, plus the random shift/turn
ayaw = ryaw + math.radians(rng.uniform(-JITTER_YAW, JITTER_YAW))
ax = rx + START_BACK * math.cos(ryaw) + rng.uniform(-JITTER_XY, JITTER_XY)
ay = ry + START_BACK * math.sin(ryaw) + rng.uniform(-JITTER_XY, JITTER_XY)


def to_world(x, y):
    return (ax + x * math.cos(ayaw) - y * math.sin(ayaw), ay + x * math.sin(ayaw) + y * math.cos(ayaw))


def r4(p):
    return [round(p[0], 4), round(p[1], 4)]


if stage.GetPrimAtPath(ROOT).IsValid():
    stage.RemovePrim(ROOT)
    print("removed old", ROOT)
UsdGeom.Xform.Define(stage, ROOT)


def look(name, rgb, rough=0.7):
    mat = UsdShade.Material.Define(stage, "%s/Looks/%s" % (ROOT, name))
    sh = UsdShade.Shader.Define(stage, "%s/Looks/%s/Shader" % (ROOT, name))
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(rough)
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    return mat


def slab(path, p0, p1, width, z, mat, thick=0.0004):
    """Flat visual strip from arena point p0 to p1 (no collision)."""
    (x0, y0), (x1, y1) = p0, p1
    L = math.hypot(x1 - x0, y1 - y0)
    cx, cy = to_world((x0 + x1) / 2, (y0 + y1) / 2)
    g = UsdGeom.Cube.Define(stage, path)
    g.CreateSizeAttr(1.0)
    x = UsdGeom.Xformable(g)
    x.AddTranslateOp().Set(Gf.Vec3d(cx, cy, z))
    x.AddRotateZOp().Set(math.degrees(ayaw + math.atan2(y1 - y0, x1 - x0)))
    x.AddScaleOp().Set(Gf.Vec3f(L, width, thick))
    UsdShade.MaterialBindingAPI.Apply(g.GetPrim()).Bind(mat)
    return g


# tape (centre lines, arena frame). The right line is open between the side lane's two lines.
hw, (s0, s1) = LANE_W / 2, SIDE_X
lines = {
    "left": [(0.0, hw), (LANE_LEN, hw)],
    "right_near": [(0.0, -hw), (s0, -hw)],
    "right_far": [(s1, -hw), (LANE_LEN, -hw)],
    "side_near": [(s0, -hw), (s0, -hw - SIDE_LEN)],
    "side_far": [(s1, -hw), (s1, -hw - SIDE_LEN)],
}
yellow_m = look("Yellow", YELLOW)
for name, (p0, p1) in lines.items():
    if name.startswith("side"):                    # drawn half a tape width longer so the corner has no notch
        p0 = (p0[0], p0[1] + TAPE_W / 2)
    slab("%s/Tape_%s" % (ROOT, name), p0, p1, TAPE_W, Z_TAPE, yellow_m)

# rescue target: a standing marker near the side lane's far end (collision only: it does not move)
rescue = ((s0 + s1) / 2, -hw - SIDE_LEN + RESCUE_IN)
g = UsdGeom.Cylinder.Define(stage, ROOT + "/RescueTarget")
g.CreateRadiusAttr(0.5); g.CreateHeightAttr(1.0); g.CreateAxisAttr("Z")
g.CreateExtentAttr([(-0.5, -0.5, -0.5), (0.5, 0.5, 0.5)])
x = UsdGeom.Xformable(g)
x.AddTranslateOp().Set(Gf.Vec3d(*to_world(*rescue), Z0 + RESCUE_SIZE[1] / 2))
x.AddScaleOp().Set(Gf.Vec3f(RESCUE_SIZE[0], RESCUE_SIZE[0], RESCUE_SIZE[1]))
UsdPhysics.CollisionAPI.Apply(g.GetPrim())
UsdShade.MaterialBindingAPI.Apply(g.GetPrim()).Bind(look("Rescue", RESCUE_RGB, 0.5))

# wooden blocks
wood_phys = UsdShade.Material.Define(stage, ROOT + "/Physics/WoodFriction")
api = UsdPhysics.MaterialAPI.Apply(wood_phys.GetPrim())
api.CreateStaticFrictionAttr().Set(0.6); api.CreateDynamicFrictionAttr().Set(0.5); api.CreateRestitutionAttr().Set(0.0)
wood_m = [look("Wood%d" % i, rgb, 0.8) for i, rgb in enumerate(WOOD)]
blocks, taken = [], []


def free_spots(n, sample):
    """n arena points from sample(), each at least BLOCK_GAP from every block placed so far."""
    out = []
    for _ in range(n):
        for _try in range(2000):
            p = sample()
            if all(math.hypot(p[0] - q[0], p[1] - q[1]) >= BLOCK_GAP for q in taken):
                taken.append(p)
                out.append(p)
                break
        else:
            print("WARNING: no free spot left for a block (lower N_MAIN / N_SIDE or BLOCK_GAP)")
    return out


def add_block(lane, i, pa):
    shape, size = BLOCKS[rng.randrange(len(BLOCKS))]
    yaw = math.degrees(ayaw) + rng.uniform(0.0, 180.0)
    path = "%s/Block_%s_%02d_%s" % (ROOT, lane, i, shape)
    if shape == "box":
        g = UsdGeom.Cube.Define(stage, path)
        g.CreateSizeAttr(1.0)
        scale, vol = Gf.Vec3f(*size), size[0] * size[1] * size[2]
    else:
        g = UsdGeom.Cylinder.Define(stage, path)
        g.CreateRadiusAttr(0.5); g.CreateHeightAttr(1.0); g.CreateAxisAttr("Z")
        g.CreateExtentAttr([(-0.5, -0.5, -0.5), (0.5, 0.5, 0.5)])
        scale, vol = Gf.Vec3f(size[0], size[0], size[1]), math.pi * (size[0] / 2) ** 2 * size[1]
    wx, wy = to_world(*pa)
    x = UsdGeom.Xformable(g)
    x.AddTranslateOp().Set(Gf.Vec3d(wx, wy, Z0 + scale[2] / 2 + 0.001))
    x.AddRotateZOp().Set(yaw)
    x.AddScaleOp().Set(scale)
    UsdPhysics.CollisionAPI.Apply(g.GetPrim())
    UsdPhysics.RigidBodyAPI.Apply(g.GetPrim())
    UsdPhysics.MassAPI.Apply(g.GetPrim()).CreateMassAttr(vol * WOOD_DENSITY)
    b = UsdShade.MaterialBindingAPI.Apply(g.GetPrim())
    b.Bind(wood_m[rng.randrange(len(wood_m))])
    b.Bind(wood_phys, UsdShade.Tokens.weakerThanDescendants, "physics")
    blocks.append({"name": path.rsplit("/", 1)[1], "lane": lane, "shape": shape, "size_m": list(size),
                   "mass_kg": round(vol * WOOD_DENSITY, 4), "arena_xy": r4(pa), "world_xy": r4((wx, wy)),
                   "yaw_deg": round(yaw, 1)})


across = hw - TAPE_W / 2 - EDGE_MARGIN             # block centres this far from a lane's centre line at most
for i, pa in enumerate(free_spots(N_MAIN, lambda: (rng.uniform(*MAIN_X), rng.uniform(-across, across)))):
    add_block("main", i, pa)
sc, sa = (s0 + s1) / 2, (s1 - s0) / 2 - TAPE_W / 2 - EDGE_MARGIN
for i, pa in enumerate(free_spots(N_SIDE, lambda: (sc + rng.uniform(-sa, sa), -hw - rng.uniform(*SIDE_S)))):
    add_block("side", i, pa)

# ground truth for automatic scoring
stop = (LANE_LEN + STOP_AFTER, 0.0)
truth = {
    "seed": seed_used,
    "arena_origin_world": r4((ax, ay)), "arena_yaw_deg": round(math.degrees(ayaw), 2),
    "robot_start_world": [round(rx, 4), round(ry, 4), round(math.degrees(ryaw), 2)],
    "lines_world": {k: [r4(to_world(*p)) for p in v] for k, v in lines.items()},
    "side_opening_world": [r4(to_world(s0, -hw)), r4(to_world(s1, -hw))],
    "rescue_target_world": r4(to_world(*rescue)),
    "stop_point_world": r4(to_world(*stop)),
    "blocks": blocks,
    "floor_z": round(Z0, 4),
    "units": "m, deg; arena frame x along the main lane from its near end, y left (the side lane runs toward -y)",
}
layer = stage.GetRootLayer().realPath
out = os.path.join(os.path.dirname(layer), "arena_truth_v2.json") if layer else None
if out:
    with open(out, "w") as f:
        json.dump(truth, f, indent=1)

print("arena v2 seed %d (set SEED = %d to repeat it)" % (seed_used, seed_used))
print("ground z %+.4f m (from %s) -> tape at z %+.4f m" % (Z0, z_src, Z_TAPE))
print("robot at (%.2f, %.2f) yaw %.1f deg | arena turned %+.1f deg from the robot's heading" % (
    rx, ry, math.degrees(ryaw), math.degrees(ayaw - ryaw)))
print("main lane %.2f x %.2f m | side lane to the right, %.2f-%.2f m along, %.2f m long | rescue marker and stop point: see the JSON" % (
    LANE_LEN, LANE_W, s0, s1, SIDE_LEN))
for b in blocks:
    print("  %-22s %-4s lane  x %.2f  y %+.2f m  %s" % (b["name"], b["lane"], *b["arena_xy"], " x ".join("%.0f" % (1000 * v) for v in b["size_m"]) + " mm"))
print("ground truth ->", out or "(stage not saved yet: File > Save first to get arena_truth_v2.json)")
print("done - press Play to check; File > Save As keeps this layout in a new file (LanderPi.usd stays as it was)")
