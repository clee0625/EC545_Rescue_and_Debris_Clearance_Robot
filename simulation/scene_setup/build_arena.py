# build_arena.py - EC545 debris-clearing lane from the RASTIC arena, around the LanderPi (Isaac Sim, Script Editor)
#
# Creates /Arena: floor patch, blue lane lines, purple target box, a green distractor line, and three 30 mm cubes
# placed at random spots INSIDE the lane. Run with the simulation STOPPED; running it again replaces /Arena only
# (new random cube spots, and a new small random offset/turn of the whole lane, so the robot can't memorise it).
# The tape is visual only (no collision): the robot drives over it like the real floor. Cubes are rigid bodies.
# TAPE = False + FIELD = True (2026-11-19): no lane; a dense debris band (30-45 cubes, 0.45-1.30 m ahead, 2.5 m wide)
# with one hidden cheapest crossing - clear_lane_v3 must cross it to the far side.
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
TAPE = True                  # False: NO lane tape at all (tests clear_lane_v3 corridor mode); cubes are scattered
                             # ahead, some inside the 40 cm corridor, some outside
FIELD = True                 # with TAPE = False: a dense debris BAND across the robot's way; the robot must cross it to
                             # the far side, clearing the route with the fewest cubes (clear_lane_v3 test)
BAND_NEAR = 0.45             # m, band starts this far ahead of the robot (boot-pose camera sees from ~0.35 m) (choice)
BAND_DEPTH = 0.85            # m, band depth: far edge 1.30 m; the farthest route corner is then ~1.5 m away, the
                             # cube-estimate range (estimate.py MAX_RANGE 1.5 m from the camera) (choice)
BAND_HALF_W = 1.25           # m, band runs +-this left/right of the robot (2.5 m wide) (choice)
FIELD_N = (50, 65)           # number of cubes in the band (choice)
ROUTE_W = 0.40               # m, route width (clear_lane_v3 CORRIDOR_W)
ROUTE_HEADINGS = list(range(-30, 31, 10))   # deg, the straight crossings clear_lane_v3 compares (relative to the start
                             # heading); +-30 keeps every route inside the band and inside the camera's range
ROUTE_MIN_ALONG, ROUTE_LEN = 0.2, 1.6       # m, part of each route that is counted (same as clear_lane_v3)
ROUTE_CUBES = (4, 6)         # cubes left inside the hidden cheapest crossing (choice)
ROUTE_MARGIN = 3             # every route more than 10 deg from the hidden one has at least this many MORE cubes (choice)
CUBE_GAP = 0.07              # m, minimum distance between cube centres
NO_TAPE_SPREAD = 0.32        # m, cube centres up to this far left/right of the robot's line when TAPE = False (choice)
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
for name, (p0, p1) in (lines.items() if TAPE else []):
    mat, w = (purple_m, TAPE_PURPLE) if name.startswith("purple") else (blue_m, TAPE_BLUE)
    slab("%s/Tape_%s" % (ROOT, name), p0, p1, w, Z_TAPE, mat)
if GREEN_LINE and TAPE:
    lines["green_mid"] = [(GREEN_SPAN[0], GREEN_Y), (GREEN_SPAN[1], GREEN_Y)]
    slab(ROOT + "/Tape_green_mid", *lines["green_mid"], TAPE_BLUE, Z_TAPE, green_m)

# cubes
cube_phys = UsdShade.Material.Define(stage, ROOT + "/Physics/CubeFriction")
api = UsdPhysics.MaterialAPI.Apply(cube_phys.GetPrim())
api.CreateStaticFrictionAttr().Set(0.6); api.CreateDynamicFrictionAttr().Set(0.5); api.CreateRestitutionAttr().Set(0.0)
cubes = []


def add_cube(i, name, rgb, wx, wy, yaw_deg, extra):
    g = UsdGeom.Cube.Define(stage, "%s/Cube_%02d_%s" % (ROOT, i, name))
    g.CreateSizeAttr(1.0)
    x = UsdGeom.Xformable(g)
    x.AddTranslateOp().Set(Gf.Vec3d(wx, wy, Z0 + CUBE / 2 + 0.001))
    x.AddRotateZOp().Set(yaw_deg)
    x.AddScaleOp().Set(Gf.Vec3f(CUBE, CUBE, CUBE))
    UsdPhysics.CollisionAPI.Apply(g.GetPrim())
    UsdPhysics.RigidBodyAPI.Apply(g.GetPrim())
    UsdPhysics.MassAPI.Apply(g.GetPrim()).CreateMassAttr(CUBE_MASS)
    b = UsdShade.MaterialBindingAPI.Apply(g.GetPrim())
    b.Bind(looks[name])
    b.Bind(cube_phys, UsdShade.Tokens.weakerThanDescendants, "physics")
    d = {"name": name, "world_xy": [round(wx, 4), round(wy, 4)], "yaw_deg": round(yaw_deg, 1)}
    d.update(extra)
    cubes.append(d)


looks = {name: look("Cube" + name, rgb, 0.5) for name, rgb in CUBE_COLORS.items()}
route = None
if not TAPE and FIELD:
    # dense band across the robot's heading (robot frame: x ahead, y left); one random straight crossing (ROUTE_W wide)
    # keeps only ROUTE_CUBES cubes, every route more than 10 deg away from it has MORE (fewest-cubes choice is unique
    # up to its direct neighbours, which may tie)
    def in_route(p, h_deg):
        h = math.radians(h_deg)
        a, lat = p[0] * math.cos(h) + p[1] * math.sin(h), -p[0] * math.sin(h) + p[1] * math.cos(h)
        return ROUTE_MIN_ALONG < a < ROUTE_LEN and abs(lat) < ROUTE_W / 2 + CUBE / 2

    def route_count(pts, h_deg):
        return sum(in_route(p, h_deg) for p in pts)
    for attempt in range(300):
        h_best = rng.choice(ROUTE_HEADINGS)
        k_in = rng.randint(*ROUTE_CUBES)
        n_tot = rng.randint(*FIELD_N)
        pts, tries = [], 0
        while len(pts) < n_tot and tries < 20000:
            tries += 1
            p = (rng.uniform(BAND_NEAR, BAND_NEAR + BAND_DEPTH), rng.uniform(-BAND_HALF_W, BAND_HALF_W))
            if any(math.hypot(p[0] - q[0], p[1] - q[1]) < CUBE_GAP for q in pts):
                continue
            if in_route(p, h_best) and route_count(pts, h_best) >= k_in:
                continue
            pts.append(p)
        counts = {h: route_count(pts, h) for h in ROUTE_HEADINGS}
        if len(pts) == n_tot and counts[h_best] == k_in and all(
                c >= k_in + ROUTE_MARGIN for h, c in counts.items() if abs(h - h_best) > 10):
            break
    else:
        print("WARNING: could not make a unique cheapest crossing - check the BAND settings")
    route = {"best_heading_rel_deg": h_best, "cubes_in_best": counts[h_best],
             "counts_per_heading": {str(h): c for h, c in counts.items()},
             "band_robot_frame": {"near": BAND_NEAR, "far": round(BAND_NEAR + BAND_DEPTH, 3), "half_width": BAND_HALF_W},
             "crossing_len_best": round(BAND_DEPTH / math.cos(math.radians(h_best)), 3)}
    cr, sr = math.cos(ryaw), math.sin(ryaw)
    names = list(CUBE_COLORS)
    for i, (px, py) in enumerate(pts):
        wx, wy = rx + cr * px - sr * py, ry + sr * px + cr * py
        add_cube(i, names[i % len(names)], CUBE_COLORS[names[i % len(names)]], wx, wy,
                 math.degrees(ryaw) + rng.uniform(-45, 45), {"robot_xy": [round(px, 4), round(py, 4)]})
else:
    for i, ((name, rgb), band) in enumerate(zip(CUBE_COLORS.items(), CUBE_X)):
        cxa = rng.uniform(*band)
        lim = (half_w(cxa) - TAPE_BLUE / 2 - CUBE_EDGE_MARGIN) if TAPE else NO_TAPE_SPREAD
        cya = rng.uniform(-lim, lim)
        wx, wy = to_world(cxa, cya)
        add_cube(i, name, rgb, wx, wy, math.degrees(ayaw) + rng.uniform(*CUBE_YAW),
                 {"arena_xy": [round(cxa, 4), round(cya, 4)]})

# ground truth for automatic scoring
truth = {
    "seed": seed_used,
    "arena_origin_world": [round(ax, 4), round(ay, 4)], "arena_yaw_deg": round(math.degrees(ayaw), 2),
    "robot_start_world": [round(rx, 4), round(ry, 4), round(math.degrees(ryaw), 2)],
    "lines_world": {k: [list(map(lambda v: round(v, 4), to_world(*p))) for p in v] for k, v in lines.items()},
    "target_box_world": [list(map(lambda v: round(v, 4), to_world(*p))) for p in
                         [(L, right_far), (L, left_purple_y), (L + T, left_purple_y_far), (L + T, right_far)]],
    "cubes": cubes,
    "tape": TAPE,                                      # False: lines_world were NOT drawn
    "floor_z": round(Z0, 4),
    "route": route,                                    # debris band only: the hidden cheapest crossing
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
if route is not None:
    print("debris band %.2f-%.2f m ahead, %.1f m wide: %d cubes | hidden cheapest crossing %+d deg with %d cube(s) | "
          "cubes per route: %s" % (BAND_NEAR, BAND_NEAR + BAND_DEPTH, 2 * BAND_HALF_W,
        len(cubes), route["best_heading_rel_deg"], route["cubes_in_best"],
        ", ".join("%s:%d" % (h, c) for h, c in route["counts_per_heading"].items())))
else:
    for c in cubes:
        print("  Cube_%-5s %.2f m along the lane, %+.2f m from centre" % (c["name"], *c["arena_xy"]))
print("ground truth ->", out or "(stage not saved yet: File > Save first to get arena_truth.json)")
print("done - press Play to check; File > Save keeps this layout")