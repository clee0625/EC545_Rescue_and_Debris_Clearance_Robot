# build_arena_v4.py (2026-12-08) = build_arena_v3.py (unchanged) with:
#   - the toy COW at its measured size (CJ's ruler photos 2026-12-08, +-3 mm): 119 mm nose to rump, body 48 mm wide,
#     legs 18 mm (belly 18 mm above the floor), back 68 mm, head top 84 mm (v3: ~100 x 50 x 79 GUESS, belly 27.5 mm).
#     Still one rigid body, 60 g GUESS; the real cow is soft foam (the sim one is rigid).
#   - an END LINE: yellow tape across the main lane at its far end (v3 had none). The rescue ends when the robot's
#     whole body is past it (CJ 2026-12-08).
#   - output arena_truth_v4.json / LanderPi_rescue_v4.usd
# Below: the v3 header.
#
# build_arena_v3.py - EC545 rescue arena with the REAL demo objects (2026-12-07, CJ: "rebuild the environment so it
# matches the color and the dimension of the objects we are going to test ... as close as possible")
#
# = build_arena_v2.py (same lane layout, tape, ground-truth JSON, random spots; v2 is unchanged) with:
#   - the lane 0.37 m wide (v2 0.40): the real yellow lane as the robot's lane detector measured it on 2026-12-05
#   - the demo objects with their measured sizes and colours (OBJECTS below; CJ's measurements of 2026-12-05,
#     +-3-4 mm). Values not measured are marked GUESS.
#   - the aluminium bar as an OBSTACLE lying ALONG the lane, BAR_GAP from one line's inner edge (CJ 2026-12-07: "bar will
#     be placed inside the lane so that the robot can go around it without having to leave the lane"; v11's detour
#     needs the bar centre 9.6-16.2 cm from the lane centre)
#   - the rescue target is the black-and-white toy COW (v2: a red cylinder), so cow_find.py can see it
# Run in Isaac Sim's Script Editor with the simulation STOPPED and LanderPi_rescue.usd (or LanderPi.usd) open:
#   exec(open("/projectnb/ece601/EC601_Manimo/EC545/simulation/scene_setup/build_arena_v4.py").read())
# It replaces /Arena only. Then File > Save As ... LanderPi_rescue_v4.usd in the SAME folder (the robot is found by a
# path relative to that folder). Ground truth -> arena_truth_v4.json next to the open stage file; the mission reads the
# rescue target from it with --truth simulation/isaacsim/arena_truth_v4.json.
# The floor stays the scene's grey grid: the demo carpet's colour is not known.

import json, math, os, random
import omni.usd
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade

SEED = None                  # None = new layout each run; an int repeats one
ROOT = "/Arena"              # same root as build_arena.py / v2: running any of them replaces the others' arena

LANE_LEN = 1.95              # m, main lane length (v2)
LANE_W = 0.37                # m, main lane width, tape centre to tape centre (real lane as detected 2026-12-05; v2 0.40)
SIDE_X = (1.10, 1.50)        # m along the main lane: the side lane's two lines (v2)
SIDE_LEN = 0.80              # m (v2)
STOP_AFTER = 0.30            # m (v2)
RESCUE_IN = 0.15             # m, the cow this far inside the side lane's far end
TAPE_W = 0.024               # m, tape width (GUESS: the real yellow tape's width is not measured)
START_BACK = 0.30            # m (v2)
BAR_GAP = 0.02               # m, free floor between the bar and the tape's inner edge (choice within CJ's plan)
BAR_X = (0.60, 0.90)         # m along the main lane where the bar's centre may lie (choice)
N_MAIN = 7                   # objects in the main lane; the rest of OBJECTS go to the side lane

# kind, shape, size (m), colour (RGB 0-1), mass (kg), friction (static, dynamic), note
#   box: length, width, height | cyl: diameter, height (standing) | cyl_lying: diameter, length
#   oct: across flats, height | frustum: bottom diameter, top diameter, height
DARK_WOOD = (0.36, 0.22, 0.12)
OBJECTS = [
    ("dark_wood_1", "box", (0.055, 0.034, 0.025), DARK_WOOD, 0.030, (0.6, 0.5), "measured range 28-40 x 47-62 x 25"),
    ("dark_wood_2", "box", (0.062, 0.040, 0.025), DARK_WOOD, 0.037, (0.6, 0.5), "measured range, largest"),
    ("dark_wood_3", "box", (0.047, 0.028, 0.025), DARK_WOOD, 0.020, (0.6, 0.5), "measured range, smallest"),
    ("dark_wood_4", "box", (0.050, 0.036, 0.025), DARK_WOOD, 0.027, (0.6, 0.5), "measured range"),
    ("light_wood_cube", "box", (0.038, 0.038, 0.032), (0.86, 0.73, 0.52), 0.028, (0.6, 0.5), "measured ~38 x 38 x 30-35"),
    ("yellow_printed", "box", (0.055, 0.032, 0.040), (0.95, 0.80, 0.08), 0.020, (0.5, 0.4), "measured 32 x 55 x 40, hollow (mass GUESS)"),
    ("gray_octagon", "oct", (0.045, 0.042), (0.48, 0.49, 0.51), 0.045, (0.5, 0.4), "measured ~45 across x 42 (mass GUESS)"),
    ("black_stopper", "frustum", (0.037, 0.044, 0.034), (0.04, 0.04, 0.04), 0.045, (0.9, 0.8), "measured 37-44 dia x 34; wide end up GUESS"),
    ("cardboard_tube", "cyl_lying", (0.049, 0.076), (0.62, 0.47, 0.31), 0.015, (0.6, 0.5), "measured ~49 dia x 76; lying GUESS"),
    ("blue_cube", "box", (0.030, 0.030, 0.030), (0.10, 0.30, 0.80), 0.020, (0.5, 0.4), "size GUESS: baseline kit cube"),
    ("green_cube", "box", (0.030, 0.030, 0.030), (0.10, 0.55, 0.25), 0.020, (0.5, 0.4), "size GUESS: baseline kit cube"),
]
BAR = ("aluminium_bar", "box", (0.115, 0.021, 0.018), (0.78, 0.79, 0.81), 0.030, (0.4, 0.3), "measured ~115 x 21 x 16-19 (L profile drawn as a box)")
COW_RGB, COW_BLACK = (0.95, 0.95, 0.93), (0.05, 0.05, 0.05)
COW_MASS = 0.060             # kg, GUESS (a small soft toy)

BLOCK_GAP = 0.10             # m, minimum distance between object centres (v2 0.09; the objects are bigger)
EDGE_MARGIN = 0.05           # m (v2)
MAIN_X = (0.30, LANE_LEN - 0.10)
SIDE_S = (0.08, SIDE_LEN - 0.30)    # the far end stays free for the cow
JITTER_XY = 0.05             # m (v2)
JITTER_YAW = 5.0             # deg (v2)
YELLOW = (0.90, 0.75, 0.05)  # tape colour (v2)
Z_TAPE = 0.0006              # m (v2)
GROUND_Z = -0.0075           # m (v2)

stage = omni.usd.get_context().get_stage()
rng = random.Random(SEED)
seed_used = SEED if SEED is not None else rng.randrange(1_000_000)
rng = random.Random(seed_used)

# robot pose (x, y, yaw) from base_link, as in v2
base = next(p for p in stage.Traverse() if p.GetName() == "base_link" and p.HasAPI(UsdPhysics.RigidBodyAPI))
M = UsdGeom.XformCache().GetLocalToWorldTransform(base)
rx, ry = M.ExtractTranslation()[0], M.ExtractTranslation()[1]
fwd = M.TransformDir(Gf.Vec3d(1, 0, 0))
ryaw = math.atan2(fwd[1], fwd[0])

# floor height, as in v2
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
_looks = {}


def look(name, rgb, rough=0.7, metal=0.0):
    if name in _looks:
        return _looks[name]
    mat = UsdShade.Material.Define(stage, "%s/Looks/%s" % (ROOT, name))
    sh = UsdShade.Shader.Define(stage, "%s/Looks/%s/Shader" % (ROOT, name))
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(rough)
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metal)
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    _looks[name] = mat
    return mat


_phys = {}


def phys_mat(fr):
    if fr not in _phys:
        m = UsdShade.Material.Define(stage, "%s/Physics/Friction_%02d_%02d" % (ROOT, round(10 * fr[0]), round(10 * fr[1])))
        api = UsdPhysics.MaterialAPI.Apply(m.GetPrim())
        api.CreateStaticFrictionAttr().Set(fr[0]); api.CreateDynamicFrictionAttr().Set(fr[1]); api.CreateRestitutionAttr().Set(0.0)
        _phys[fr] = m
    return _phys[fr]


def slab(path, p0, p1, width, z, mat, thick=0.0004):
    """Flat visual strip from arena point p0 to p1 (no collision), as in v2."""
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


def prism_mesh(path, n, r_bot, r_top, h, phase=0.0):
    """Closed n-sided prism / frustum mesh, base at z = 0 (local), radius to the CORNERS."""
    pts, idx, cnt = [], [], []
    for k in range(n):
        a = phase + 2 * math.pi * k / n
        pts.append(Gf.Vec3f(r_bot * math.cos(a), r_bot * math.sin(a), 0.0))
    for k in range(n):
        a = phase + 2 * math.pi * k / n
        pts.append(Gf.Vec3f(r_top * math.cos(a), r_top * math.sin(a), h))
    for k in range(n):                                    # sides
        k2 = (k + 1) % n
        idx += [k, k2, n + k2, n + k]; cnt.append(4)
    idx += list(range(n - 1, -1, -1)); cnt.append(n)     # bottom (facing down)
    idx += list(range(n, 2 * n)); cnt.append(n)          # top
    g = UsdGeom.Mesh.Define(stage, path)
    g.CreatePointsAttr(pts); g.CreateFaceVertexIndicesAttr(idx); g.CreateFaceVertexCountsAttr(cnt)
    g.CreateSubdivisionSchemeAttr("none")
    r = max(r_bot, r_top)
    g.CreateExtentAttr([(-r, -r, 0.0), (r, r, h)])
    return g


def rigid(prim, mass, fr, convex=False):
    UsdPhysics.CollisionAPI.Apply(prim)
    if convex:
        UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr().Set("convexHull")
    UsdPhysics.RigidBodyAPI.Apply(prim)
    UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(mass)
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(phys_mat(fr), UsdShade.Tokens.weakerThanDescendants, "physics")


def add_object(spec, lane, pa, yaw_deg):
    name, shape, size, rgb, mass, fr, note = spec
    path = "%s/Obj_%s_%s" % (ROOT, lane, name)
    wx, wy = to_world(*pa)
    if shape == "box":
        g = UsdGeom.Cube.Define(stage, path); g.CreateSizeAttr(1.0)
        x = UsdGeom.Xformable(g)
        x.AddTranslateOp().Set(Gf.Vec3d(wx, wy, Z0 + size[2] / 2 + 0.001))
        x.AddRotateZOp().Set(yaw_deg)
        x.AddScaleOp().Set(Gf.Vec3f(*size))
        rigid(g.GetPrim(), mass, fr)
        top = size[2]
    elif shape == "cyl_lying":
        g = UsdGeom.Cylinder.Define(stage, path)
        g.CreateRadiusAttr(0.5); g.CreateHeightAttr(1.0); g.CreateAxisAttr("X")
        g.CreateExtentAttr([(-0.5, -0.5, -0.5), (0.5, 0.5, 0.5)])
        x = UsdGeom.Xformable(g)
        x.AddTranslateOp().Set(Gf.Vec3d(wx, wy, Z0 + size[0] / 2 + 0.001))
        x.AddRotateZOp().Set(yaw_deg)
        x.AddScaleOp().Set(Gf.Vec3f(size[1], size[0], size[0]))
        rigid(g.GetPrim(), mass, fr)
        top = size[0]
    elif shape in ("oct", "frustum"):
        if shape == "oct":                                # across FLATS -> corner radius
            rb = rt = size[0] / 2 / math.cos(math.pi / 8); h = size[1]; n = 8
        else:
            rb, rt, h, n = size[0] / 2, size[1] / 2, size[2], 24
        g = prism_mesh(path, n, rb, rt, h, phase=math.pi / 8 if shape == "oct" else 0.0)
        x = UsdGeom.Xformable(g)
        x.AddTranslateOp().Set(Gf.Vec3d(wx, wy, Z0 + 0.001))
        x.AddRotateZOp().Set(yaw_deg)
        rigid(g.GetPrim(), mass, fr, convex=True)
        top = h
    else:
        raise ValueError(shape)
    UsdShade.MaterialBindingAPI.Apply(g.GetPrim()).Bind(look(name.rstrip("_0123456789"), rgb, 0.35 if "bar" in name else 0.7,
                                                               0.8 if "bar" in name else 0.0))
    return {"name": name, "lane": lane, "shape": shape, "size_m": list(size), "top_m": round(top, 4), "mass_kg": mass,
            "arena_xy": r4(pa), "world_xy": r4((wx, wy)), "yaw_deg": round(yaw_deg, 1), "note": note}


def add_cow(pa, yaw_deg):
    """Toy cow as ONE rigid body: white body, head and legs (boxes) + black patches. v4: measured 119 long (nose to
    rump) x 48 wide, belly 18 mm up, back 68 mm, head top 84 mm (CJ's photos 2026-12-08)."""
    path = ROOT + "/RescueCow"
    wx, wy = to_world(*pa)
    cow = UsdGeom.Xform.Define(stage, path)
    x = UsdGeom.Xformable(cow)
    x.AddTranslateOp().Set(Gf.Vec3d(wx, wy, Z0 + 0.001))
    x.AddRotateZOp().Set(yaw_deg)
    white, black = look("CowWhite", COW_RGB, 0.6), look("CowBlack", COW_BLACK, 0.6)
    parts = [  # name, centre (x, y, z), size (x, y, z), look
        ("body", (-0.007, 0.0, 0.043), (0.105, 0.048, 0.050), white),     # x -0.0595..0.0455, z 0.018..0.068
        ("head", (0.0445, 0.0, 0.066), (0.030, 0.034, 0.036), white),     # nose at x 0.0595, top 0.084
        ("leg_fl", (0.030, 0.015, 0.009), (0.016, 0.016, 0.018), white),
        ("leg_fr", (0.030, -0.015, 0.009), (0.016, 0.016, 0.018), white),
        ("leg_bl", (-0.045, 0.015, 0.009), (0.016, 0.016, 0.018), white),
        ("leg_br", (-0.045, -0.015, 0.009), (0.016, 0.016, 0.018), white),
        ("patch_l", (-0.020, 0.0245, 0.045), (0.035, 0.002, 0.025), black),
        ("patch_r", (0.000, -0.0245, 0.042), (0.030, 0.002, 0.022), black),
        ("patch_top", (-0.025, 0.0, 0.0690), (0.040, 0.030, 0.002), black),
        ("muzzle", (0.0605, 0.0, 0.058), (0.003, 0.024, 0.014), black),
    ]
    for nm, c, s, lk in parts:
        g = UsdGeom.Cube.Define(stage, "%s/%s" % (path, nm)); g.CreateSizeAttr(1.0)
        gx = UsdGeom.Xformable(g)
        gx.AddTranslateOp().Set(Gf.Vec3d(*c)); gx.AddScaleOp().Set(Gf.Vec3f(*s))
        UsdShade.MaterialBindingAPI.Apply(g.GetPrim()).Bind(lk)
        if not nm.startswith(("patch", "muzzle")):
            UsdPhysics.CollisionAPI.Apply(g.GetPrim())
    UsdPhysics.RigidBodyAPI.Apply(cow.GetPrim())
    UsdPhysics.MassAPI.Apply(cow.GetPrim()).CreateMassAttr(COW_MASS)
    UsdShade.MaterialBindingAPI.Apply(cow.GetPrim()).Bind(phys_mat((0.8, 0.7)), UsdShade.Tokens.weakerThanDescendants, "physics")
    return {"name": "RescueCow", "size_m": [0.119, 0.048, 0.084], "mass_kg": COW_MASS, "arena_xy": r4(pa),
            "world_xy": r4((wx, wy)), "yaw_deg": round(yaw_deg, 1), "belly_m": 0.018, "back_m": 0.068,
            "note": "measured from CJ's ruler photos 2026-12-08 (+-3 mm); mass GUESS; real cow is soft foam"}


# tape (v2, with LANE_W 0.37)
hw, (s0, s1) = LANE_W / 2, SIDE_X
lines = {
    "left": [(0.0, hw), (LANE_LEN, hw)],
    "right_near": [(0.0, -hw), (s0, -hw)],
    "right_far": [(s1, -hw), (LANE_LEN, -hw)],
    "side_near": [(s0, -hw), (s0, -hw - SIDE_LEN)],
    "side_far": [(s1, -hw), (s1, -hw - SIDE_LEN)],
    "end": [(LANE_LEN, -hw - TAPE_W / 2), (LANE_LEN, hw + TAPE_W / 2)],   # v4: the main lane's end line
}
yellow_m = look("Yellow", YELLOW)
for name, (p0, p1) in lines.items():
    if name.startswith("side"):
        p0 = (p0[0], p0[1] + TAPE_W / 2)
    slab("%s/Tape_%s" % (ROOT, name), p0, p1, TAPE_W, Z_TAPE, yellow_m)

# the cow at the side lane's far end (the rescue target)
rescue = ((s0 + s1) / 2, -hw - SIDE_LEN + RESCUE_IN)
cow = add_cow(rescue, math.degrees(ayaw) + rng.uniform(0.0, 360.0))

taken = [rescue]


def free_spots(n, sample):
    out = []
    for _ in range(n):
        for _try in range(4000):
            p = sample()
            if all(math.hypot(p[0] - q[0], p[1] - q[1]) >= BLOCK_GAP for q in taken):
                taken.append(p); out.append(p)
                break
        else:
            print("WARNING: no free spot left for an object (lower N_MAIN or BLOCK_GAP)")
    return out


# the bar: ALONG the lane, BAR_GAP from a line's inner edge (side chosen at random)
side = rng.choice((1.0, -1.0))
bar_y = side * (hw - TAPE_W / 2 - BAR_GAP - BAR[2][1] / 2)
bar_p = (rng.uniform(*BAR_X), bar_y)
taken.append(bar_p)
bar = add_object(BAR, "main", bar_p, math.degrees(ayaw) + rng.uniform(-3.0, 3.0))
bar["obstacle"] = True

objs = []
order = list(OBJECTS)
rng.shuffle(order)
across = hw - TAPE_W / 2 - EDGE_MARGIN
main = order[:N_MAIN]
side_objs = order[N_MAIN:]
for spec, pa in zip(main, free_spots(len(main), lambda: (rng.uniform(*MAIN_X), rng.uniform(-across, across)))):
    objs.append(add_object(spec, "main", pa, math.degrees(ayaw) + rng.uniform(0.0, 180.0)))
sc, sa = (s0 + s1) / 2, (s1 - s0) / 2 - TAPE_W / 2 - EDGE_MARGIN
for spec, pa in zip(side_objs, free_spots(len(side_objs), lambda: (sc + rng.uniform(-sa, sa), -hw - rng.uniform(*SIDE_S)))):
    objs.append(add_object(spec, "side", pa, math.degrees(ayaw) + rng.uniform(0.0, 180.0)))

stop = (LANE_LEN + STOP_AFTER, 0.0)
truth = {
    "version": 4, "seed": seed_used,
    "arena_origin_world": r4((ax, ay)), "arena_yaw_deg": round(math.degrees(ayaw), 2),
    "robot_start_world": [round(rx, 4), round(ry, 4), round(math.degrees(ryaw), 2)],
    "lane_width_m": LANE_W, "tape_width_m": TAPE_W,
    "lines_world": {k: [r4(to_world(*p)) for p in v] for k, v in lines.items()},
    "side_opening_world": [r4(to_world(s0, -hw)), r4(to_world(s1, -hw))],
    "rescue_target_world": r4(to_world(*rescue)),
    "rescue_cow": cow,
    "obstacle_bar": bar,
    "stop_point_world": r4(to_world(*stop)),
    "blocks": objs,
    "floor_z": round(Z0, 4),
    "units": "m, deg; arena frame x along the main lane from its near end, y left (the side lane runs toward -y)",
}
layer = stage.GetRootLayer().realPath
out = os.path.join(os.path.dirname(layer), "arena_truth_v4.json") if layer else None
if out:
    with open(out, "w") as f:
        json.dump(truth, f, indent=1)

print("arena v4 seed %d (set SEED = %d to repeat it)" % (seed_used, seed_used))
print("ground z %+.4f m (from %s) | lane %.2f m wide, tape %.0f mm" % (Z0, z_src, LANE_W, 1000 * TAPE_W))
print("bar along the lane, %s side, centre %.3f m from the lane centre, %.0f mm from the tape's inner edge" % (
    "left" if side > 0 else "right", abs(bar_y), 1000 * BAR_GAP))
for b in objs:
    print("  %-16s %-4s lane  x %.2f  y %+.2f m  %s" % (b["name"], b["lane"], *b["arena_xy"], " x ".join("%.0f" % (1000 * v) for v in b["size_m"]) + " mm"))
print("cow (rescue target) at arena (%.2f, %+.2f)" % tuple(cow["arena_xy"]))
print("ground truth ->", out or "(stage not saved yet: File > Save first to get arena_truth_v4.json)")
print("done - press Play to check; then File > Save As LanderPi_rescue_v4.usd in the same folder")
