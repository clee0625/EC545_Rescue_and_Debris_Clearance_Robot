# generate_mission_env.py - random pick-and-place layout for the LanderPi (Isaac Sim 6.1, Script Editor)
#
# Creates /MissionEnv: two solid "tables" and one blue cube, at random places around the robot.
# Run with the simulation STOPPED. Running it again replaces /MissionEnv (only that prim) with a new layout.
# The layout stays until you run it again; File > Save keeps it across restarts.
#
# Sizes (derived 2026-10-29 from the LanderPi model, see chat):
#   - jaw gap 48.6 mm open / ~10.6 mm closed  -> 30 mm cube
#   - lidar scan plane 9.3 cm high             -> tables are solid blocks 10 cm high (lower ones are invisible to it)
#   - top-down reach only ~9-12 cm in front of the shoulder -> cube within 1.5-3 cm (centre) of one table edge
# Values marked "choice" are not from a source; change them when the real objects are known.

import math, random
import omni.usd
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade

SEED = None                         # None = new random layout each run; an int repeats a layout
TABLE_SIZE = (0.25, 0.25, 0.10)     # m (x, y, height)
CUBE = 0.030                        # m edge
CUBE_MASS = 0.020                   # kg (choice)
TABLE_R = (0.6, 1.5)                # m, table centre distance from the robot
TABLE_MIN_GAP = 1.5                 # m, between table centres
TABLE_MAX_GAP = 5.0                 # m, between table centres (with TABLE_R up to 1.5 m the gap can't exceed 3 m)
CUBE_INSET = (0.015, 0.030)         # m, cube centre distance from the chosen table edge
CUBE_CORNER_MARGIN = 0.03           # m, keep the cube this far from the table corners (along the edge)
TABLE_FRICTION = (0.8, 0.6)         # static, dynamic (choice)
CUBE_FRICTION = (0.6, 0.5)          # static, dynamic (choice)
ROOT = "/MissionEnv"

stage = omni.usd.get_context().get_stage()
rng = random.Random(SEED)
seed_used = SEED if SEED is not None else rng.randrange(1_000_000)
rng = random.Random(seed_used)

# robot pose (x, y, yaw) from base_link
base = next(p for p in stage.Traverse() if p.GetName() == "base_link" and p.HasAPI(UsdPhysics.RigidBodyAPI))
M = UsdGeom.XformCache().GetLocalToWorldTransform(base)
rx, ry = M.ExtractTranslation()[0], M.ExtractTranslation()[1]
fwd = M.TransformDir(Gf.Vec3d(1, 0, 0))
ryaw = math.atan2(fwd[1], fwd[0])

if stage.GetPrimAtPath(ROOT).IsValid():
    stage.RemovePrim(ROOT)
    print("removed old", ROOT)
UsdGeom.Xform.Define(stage, ROOT)


def surface(name, rgb):
    mat = UsdShade.Material.Define(stage, "%s/Looks/%s" % (ROOT, name))
    sh = UsdShade.Shader.Define(stage, "%s/Looks/%s/Shader" % (ROOT, name))
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.6)
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    return mat


def physics_material(name, fr):
    mat = UsdShade.Material.Define(stage, "%s/Physics/%s" % (ROOT, name))
    api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    api.CreateStaticFrictionAttr().Set(fr[0]); api.CreateDynamicFrictionAttr().Set(fr[1])
    api.CreateRestitutionAttr().Set(0.0)
    return mat


def box(path, size, pos, yaw, look, phys):
    g = UsdGeom.Cube.Define(stage, path)
    g.CreateSizeAttr(1.0)
    x = UsdGeom.Xformable(g)
    x.AddTranslateOp().Set(Gf.Vec3d(*pos))
    x.AddRotateZOp().Set(math.degrees(yaw))
    x.AddScaleOp().Set(Gf.Vec3f(*size))
    UsdPhysics.CollisionAPI.Apply(g.GetPrim())
    b = UsdShade.MaterialBindingAPI.Apply(g.GetPrim())
    b.Bind(look)
    b.Bind(phys, UsdShade.Tokens.weakerThanDescendants, "physics")
    return g


table_look = surface("TableLook", (0.55, 0.45, 0.35))
cube_look = surface("CubeBlue", (0.05, 0.15, 0.9))
table_phys = physics_material("TableFriction", TABLE_FRICTION)
cube_phys = physics_material("CubeFriction", CUBE_FRICTION)

# two tables: random distance/bearing around the robot, random yaw, kept apart
tables = []
for _ in range(1000):
    r, b = rng.uniform(*TABLE_R), rng.uniform(-math.pi, math.pi)
    cand = (rx + r * math.cos(b), ry + r * math.sin(b), rng.uniform(-math.pi, math.pi))
    if all(TABLE_MIN_GAP <= math.hypot(cand[0] - t[0], cand[1] - t[1]) <= TABLE_MAX_GAP for t in tables):
        tables.append(cand)
    if len(tables) == 2:
        break
assert len(tables) == 2, "could not place two tables - check TABLE_R / TABLE_MIN_GAP / TABLE_MAX_GAP"
print("table gap %.2f m (allowed %.1f-%.1f)" % (math.hypot(tables[0][0] - tables[1][0], tables[0][1] - tables[1][1]),
                                              TABLE_MIN_GAP, TABLE_MAX_GAP))

for i, (tx, ty, tyaw) in enumerate(tables):
    box("%s/Table%d" % (ROOT, i + 1), TABLE_SIZE, (tx, ty, TABLE_SIZE[2] / 2), tyaw, table_look, table_phys)

# cube: random table, random edge, random spot along that edge, 1.5-3 cm (centre) in from it
k = rng.randrange(2)
tx, ty, tyaw = tables[k]
edge = rng.randrange(4)                                   # 0 = +x, 1 = +y, 2 = -x, 3 = -y side (table frame)
half = TABLE_SIZE[0] / 2 if edge in (0, 2) else TABLE_SIZE[1] / 2
along_half = (TABLE_SIZE[1] if edge in (0, 2) else TABLE_SIZE[0]) / 2 - CUBE / 2 - CUBE_CORNER_MARGIN
inset, along = rng.uniform(*CUBE_INSET), rng.uniform(-along_half, along_half)
n_ang = tyaw + edge * math.pi / 2                         # outward normal of that edge in the world
lx, ly = half - inset, along                              # in the edge's own frame (x = outward)
cx = tx + lx * math.cos(n_ang) - ly * math.sin(n_ang)
cy = ty + lx * math.sin(n_ang) + ly * math.cos(n_ang)
cz = TABLE_SIZE[2] + CUBE / 2 + 0.001
cube = box("%s/BlueCube" % ROOT, (CUBE, CUBE, CUBE), (cx, cy, cz), tyaw, cube_look, cube_phys)
UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim())
UsdPhysics.MassAPI.Apply(cube.GetPrim()).CreateMassAttr(CUBE_MASS)


def rel(x, y):
    dx, dy = x - rx, y - ry
    return math.hypot(dx, dy), math.degrees(math.atan2(dy, dx) - ryaw)


print("layout seed %d (set SEED = %d to repeat it)" % (seed_used, seed_used))
print("robot at (%.2f, %.2f), yaw %.0f deg" % (rx, ry, math.degrees(ryaw)))
for i, (tx2, ty2, tyaw2) in enumerate(tables):
    d, a = rel(tx2, ty2)
    print("  Table%d  world (%.2f, %.2f) yaw %4.0f deg | %.2f m from robot at %+.0f deg%s" % (
        i + 1, tx2, ty2, math.degrees(tyaw2), d, (a + 180) % 360 - 180, "  <- cube" if i == k else ""))
print("  BlueCube world (%.3f, %.3f, %.3f) | edge %d of Table%d, %.1f cm in from it" % (cx, cy, cz, edge, k + 1, inset * 100))
print("done - press Play to check; File > Save keeps this layout")
