# build_arena.py - EC545 debris-clearing lane from the RASTIC arena, around the LanderPi (Isaac Sim, Script Editor)
#
# Creates /Arena: floor patch, blue lane lines, purple target box, a green distractor line, and three 30 mm cubes
# placed at random spots INSIDE the lane. Run with the simulation STOPPED; running it again replaces /Arena only
# (new random cube spots, and a new small random offset/turn of the whole lane, so the robot can't memorise it).
# The tape is visual only (no collision): the robot drives over it like the real floor. Cubes are rigid bodies.
#
# Layout (CJ's measurements, 2026-11-19, photo IMG_2770; taken as tape-centre to tape-centre, TO CONFIRM):
#
#        start line (blue)          lane, 1.95 m             purple line   target box   blue line
#   robot  |=======================================================|############|
#   start  |  39 cm wide at the start ...................... 40-41 cm wide       |  40 cm long
#          |=======================================================|############|
#                                                                   33 cm wide at the purple line,
#                                                                   41 cm at the far blue line
#
# Arena frame: x along the lane (forward from the start line), y to the left, origin = lane centre on the start line.
# Values marked "choice" are not measured yet: change them when they are.
# Ground truth for automatic checks (lines, target box, cubes, in world coordinates) goes to arena_truth.json
# next to the open stage file, so perception can be scored without watching the run.

import json, math, os, random
import omni.usd
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade

SEED = None                  # None = new layout each run; an int repeats one
ROOT = "/Arena"

# --- measured (m) -----------------------------------------------------------------------------------------------
LANE_LEN = 1.95              # start line -> purple line, both sides
LANE_W_START = 0.39          # lane width at the start line
LANE_W_END = 0.41            # lane width at the target end (40-41 cm measured)
TARGET_LEN = 0.40            # purple line -> far blue line
TARGET_W_NEAR = 0.33         # at the purple line: purple side line to right blue line
TARGET_W_FAR = 0.41          # at the far blue line
# --- choice (measure these) ---------------------------------------------------------------------------------------
TAPE_BLUE = 0.024            # tape width (choice)
TAPE_PURPLE = 0.040          # tape width (choice; the purple tape looks wider in the photo)
START_BACK = 0.30            # robot centre this far behind the start line (choice)
CROSS_EXTRA = 0.60           # crossing lines run this far past the lane on each side (choice)
GREEN_LINE = True            # a green tape line inside the lane, as on the real floor (a distractor; choice)
GREEN_Y = -0.06              # its offset from the lane centre (choice)
GREEN_SPAN = (0.10, 1.40)    # where along the lane it runs (choice; the real one is broken in places)
CUBE = 0.030                 # cube edge (LanderPi kit cubes, 3 cm)
CUBE_MASS = 0.020            # kg (choice)
CUBE_COLORS = {"Red": (0.80, 0.05, 0.05), "Green": (0.05, 0.65, 0.15), "Blue": (0.05, 0.15, 0.90)}  # (choice)
CUBE_X = [(0.35, 0.65), (0.85, 1.15), (1.35, 1.65)]   # m from the start line, one cube per band (choice)
CUBE_EDGE_MARGIN = 0.05      # cube centre at least this far inside the lane's inner tape edge
CUBE_YAW = (-45.0, 45.0)     # deg, random turn of each cube
JITTER_XY = 0.05             # m, random shift of the whole lane (adaptive: the lane isn't always where expected)
JITTER_YAW = 5.0             # deg, random turn of the whole lane
FLOOR = (0.80, 0.80, 0.78)   # light grey tiles
BLUE, PURPLE, GREEN = (0.05, 0.18, 0.62), (0.45, 0.20, 0.62), (0.22, 0.60, 0.25)
Z_FLOOR, Z_TAPE = 0.0002, 0.0006   # visual layers just above the ground plane
GROUND_Z = -0.0075          # m, ground height if no ground-plane prim is found (measured from the wheels, 2026-11-19)
FLOOR_PATCH = False          # False: no grey floor slab - give the ground plane its own (beige) material; only the tape
                             # and cubes are placed. True: the old grey FLOOR patch under the arena

stage = omni.usd.get_context().get_stage()
rng = random.Random(SEED)
seed_used = SEED if SEED is not None else rng.randrange(1_000_000)
rng = random.Random(seed_used)

# robot pose (x, y, yaw) from base_link, as in generate_mission_env.py
base = next(p for p in stage.Traverse() if p.GetName() == "base_link" and p.HasAPI(UsdPhysics.RigidBodyAPI))
M = UsdGeom.XformCache().GetLocalToWorldTransform(base)
rx, ry = M.ExtractTranslation()[0], M.ExtractTranslation()[1]
fwd = M.TransformDir(Gf.Vec3d(1, 0, 0))
ryaw = math.atan2(fwd[1], fwd[0])

# floor height: the tape must lie on the ground the robot and the cubes stand on. That ground is NOT always z = 0:
# in LanderPi.usd it is ~7.5 mm lower (wheel centres settle at z 0.025 with a 0.0325 m wheel, check_wheel_contact.py,
# 2026-11-19). First choice: a prim named like a ground plane in the stage (top of its bounds); else GROUND_Z.
Z0, z_src = GROUND_Z, "GROUND_Z setting"
_bb = UsdGeom.BBoxCache(0, [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.guide])
for _p in stage.Traverse():
    if "ground" in _p.GetName().lower() and not str(_p.GetPath()).startswith(ROOT) and _p.IsA(UsdGeom.Gprim):
        _r = _bb.ComputeWorldBound(_p).ComputeAlignedRange()
        _z = _r.GetMax()[2] if not _r.IsEmpty() else UsdGeom.XformCache().GetLocalToWorldTransform(_p).ExtractTranslation()[2]
        if abs(_z) < 0.1:
            Z0, z_src = _z, str(_p.GetPath())
            break
Z_FLOOR, Z_TAPE = Z0 + Z_FLOOR, Z0 + Z_TAPE

# arena origin: START_BACK ahead of the robot, plus the random shift/turn
ayaw = ryaw + math.radians(rng.uniform(-JITTER_YAW, JITTER_YAW))
ax = rx + START_BACK * math.cos(ryaw) + rng.uniform(-JITTER_XY, JITTER_XY)
ay = ry + START_BACK * math.sin(ryaw) + rng.uniform(-JITTER_XY, JITTER_XY)


def to_world(x, y):
    return (ax + x * math.cos(ayaw) - y * math.sin(ayaw), ay + x * math.sin(ayaw) + y * math.cos(ayaw))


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


floor_m, blue_m, purple_m, green_m = look("Floor", FLOOR, 0.9), look("Blue", BLUE), look("Purple", PURPLE), look("Green", GREEN)


def half_w(x):          # lane half-width (tape centre) at distance x along the lane
    t = min(max(x / LANE_LEN, 0.0), 1.0)
    return (LANE_W_START + t * (LANE_W_END - LANE_W_START)) / 2


L, T = LANE_LEN, TARGET_LEN
hw0, hwL = half_w(0.0), half_w(L)
right_far = -hwL                                   # right lane line continues straight past the purple line
left_purple_y = right_far + TARGET_W_NEAR          # purple side line of the target box (near end)
left_purple_y_far = right_far + TARGET_W_FAR       # (far end; the box is slightly wider there)
lines = {}

if FLOOR_PATCH:
    slab(ROOT + "/FloorPatch", (-START_BACK - 0.4, 0), (L + T + 0.4, 0), 2 * (hwL + CROSS_EXTRA + 0.3), Z_FLOOR, floor_m)
lines["start_blue"] = [(0.0, hw0 + CROSS_EXTRA), (0.0, -hw0 - CROSS_EXTRA)]
lines["left_blue"] = [(0.0, hw0), (L, hwL)]           # stops at the purple crossing: the target box's left side is purple
lines["right_blue"] = [(0.0, -hw0), (L + T, -hwL)]
lines["purple_cross"] = [(L, hwL + CROSS_EXTRA), (L, -hwL - CROSS_EXTRA)]
lines["purple_side"] = [(L, left_purple_y), (L + T, left_purple_y_far)]
lines["far_blue"] = [(L + T, hwL + CROSS_EXTRA), (L + T, -hwL - CROSS_EXTRA)]
for name, (p0, p1) in lines.items():
    mat, w = (purple_m, TAPE_PURPLE) if name.startswith("purple") else (blue_m, TAPE_BLUE)
    slab("%s/Tape_%s" % (ROOT, name), p0, p1, w, Z_TAPE, mat)
if GREEN_LINE:
    lines["green_mid"] = [(GREEN_SPAN[0], GREEN_Y), (GREEN_SPAN[1], GREEN_Y)]
    slab(ROOT + "/Tape_green_mid", *lines["green_mid"], TAPE_BLUE, Z_TAPE, green_m)

# cubes: one per band, alternating sides at random, inside the lane
cube_phys = UsdShade.Material.Define(stage, ROOT + "/Physics/CubeFriction")
api = UsdPhysics.MaterialAPI.Apply(cube_phys.GetPrim())
api.CreateStaticFrictionAttr().Set(0.6); api.CreateDynamicFrictionAttr().Set(0.5); api.CreateRestitutionAttr().Set(0.0)
cubes = []
for (name, rgb), band in zip(CUBE_COLORS.items(), CUBE_X):
    cxa = rng.uniform(*band)
    lim = half_w(cxa) - TAPE_BLUE / 2 - CUBE_EDGE_MARGIN
    cya = rng.uniform(-lim, lim)
    yaw = rng.uniform(*CUBE_YAW)
    wx, wy = to_world(cxa, cya)
    g = UsdGeom.Cube.Define(stage, "%s/Cube_%s" % (ROOT, name))
    g.CreateSizeAttr(1.0)
    x = UsdGeom.Xformable(g)
    x.AddTranslateOp().Set(Gf.Vec3d(wx, wy, Z0 + CUBE / 2 + 0.001))
    x.AddRotateZOp().Set(math.degrees(ayaw) + yaw)
    x.AddScaleOp().Set(Gf.Vec3f(CUBE, CUBE, CUBE))
    UsdPhysics.CollisionAPI.Apply(g.GetPrim())
    UsdPhysics.RigidBodyAPI.Apply(g.GetPrim())
    UsdPhysics.MassAPI.Apply(g.GetPrim()).CreateMassAttr(CUBE_MASS)
    b = UsdShade.MaterialBindingAPI.Apply(g.GetPrim())
    b.Bind(look("Cube" + name, rgb, 0.5))
    b.Bind(cube_phys, UsdShade.Tokens.weakerThanDescendants, "physics")
    cubes.append({"name": name, "arena_xy": [round(cxa, 4), round(cya, 4)], "world_xy": [round(wx, 4), round(wy, 4)],
                  "yaw_deg": round(math.degrees(ayaw) + yaw, 1)})

# ground truth for automatic scoring
truth = {
    "seed": seed_used,
    "arena_origin_world": [round(ax, 4), round(ay, 4)], "arena_yaw_deg": round(math.degrees(ayaw), 2),
    "robot_start_world": [round(rx, 4), round(ry, 4), round(math.degrees(ryaw), 2)],
    "lines_world": {k: [list(map(lambda v: round(v, 4), to_world(*p))) for p in v] for k, v in lines.items()},
    "target_box_world": [list(map(lambda v: round(v, 4), to_world(*p))) for p in
                         [(L, right_far), (L, left_purple_y), (L + T, left_purple_y_far), (L + T, right_far)]],
    "cubes": cubes,
    "floor_z": round(Z0, 4),
    "units": "m, deg; arena frame x along the lane from the start line, y left",
}
layer = stage.GetRootLayer().realPath
out = os.path.join(os.path.dirname(layer), "arena_truth.json") if layer else None
if out:
    with open(out, "w") as f:
        json.dump(truth, f, indent=1)

print("arena seed %d (set SEED = %d to repeat it)" % (seed_used, seed_used))
print("ground z %+.4f m (from %s) -> tape at z %+.4f m%s" % (Z0, z_src, Z_TAPE, " | grey floor patch ON" if FLOOR_PATCH else " | no floor patch: the ground plane's own material shows"))
print("robot at (%.2f, %.2f) yaw %.1f deg | lane turned %+.1f deg from the robot's heading" % (
    rx, ry, math.degrees(ryaw), math.degrees(ayaw - ryaw)))
for c in cubes:
    print("  Cube_%-5s %.2f m along the lane, %+.2f m from centre" % (c["name"], *c["arena_xy"]))
print("ground truth ->", out or "(stage not saved yet: File > Save first to get arena_truth.json)")
print("done - press Play to check; File > Save keeps this layout")
