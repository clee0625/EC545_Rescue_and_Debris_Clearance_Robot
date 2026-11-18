# cube_truth.py - paste into Isaac Sim's Script Editor (Window > Script Editor) and Run (sim paused or playing).
# Prints the blue cube's pose in the robot frame (base_link) and the arm (IK) frame, next to the tray spot pick.py uses.
import math
import omni.usd
from pxr import Usd, UsdGeom, Gf

AX, ZOFF = 0.0446, 0.152 - 0.1006
TRAY_ARM = (-0.10, 0.0, 0.079 + 0.015 + ZOFF)          # pick.py: TRAY_X_ARM, 0, TRAY_TOP_R + half cube + ZOFF

stage = omni.usd.get_context().get_stage()
cube = stage.GetPrimAtPath("/MissionEnv/BlueCube")
base = None
for p in Usd.PrimRange(stage.GetPseudoRoot(), Usd.TraverseInstanceProxies()):
    if p.GetName() == "base_link" and p.IsA(UsdGeom.Xformable):
        base = p; break
print("cube:", cube.GetPath() if cube else None, "| base_link:", base.GetPath() if base else None)

tc = UsdGeom.XformCache(Usd.TimeCode.Default())
Mc, Mb = tc.GetLocalToWorldTransform(cube), tc.GetLocalToWorldTransform(base)
rel = Mc * Mb.GetInverse()                      # cube in base_link (USD row-vector convention)
t = rel.ExtractTranslation()
R = rel.ExtractRotationMatrix()
up = max(range(3), key=lambda i: abs(R[i][2]))  # the cube axis pointing up
h = [i for i in range(3) if i != up][0]          # a horizontal cube axis
yaw = math.degrees(math.atan2(R[h][1], R[h][0]))
yaw90 = (yaw + 45) % 90 - 45                    # a cube looks the same every 90 deg
zc = max(abs(R[i][2]) for i in range(3))       # whichever cube axis is most vertical (any face can be down)
tilt = math.degrees(math.acos(min(1.0, zc)))
arm = (t[0] - AX, t[1], t[2] + ZOFF)
print("cube in base_link: x %.4f  y %.4f  z %.4f m | yaw %.1f deg (mod 90: %.1f) | tilt %.1f deg" % (t[0], t[1], t[2], yaw, yaw90, tilt))
print("cube in arm frame: (%.4f, %.4f, %.4f) | tray spot used by pick.py (%.4f, %.4f, %.4f)" % (*arm, *TRAY_ARM))
print("offset from tray spot: dx %+.1f  dy %+.1f  dz %+.1f mm" % tuple(1000 * (a - b) for a, b in zip(arm, TRAY_ARM)))
