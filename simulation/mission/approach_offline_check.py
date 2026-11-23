"""offline check of the APPROACH (track) phase: fake robot + fake vision, real track_pick code. No ROS."""
import sys, types, math, time, threading, importlib.util
MISSION, PERC, FILE = sys.argv[1], sys.argv[2], sys.argv[3]
DELAY, PERIOD, UNDER = float(sys.argv[4]), float(sys.argv[5]), 0.93      # processing delay, frame period, real/commanded travel
class Twist:
    def __init__(self):
        self.linear = types.SimpleNamespace(x=0.0, y=0.0, z=0.0); self.angular = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)
def mod(name, **kw):
    m = types.ModuleType(name); m.__dict__.update(kw); sys.modules[name] = m; return m
class Any:
    def __init__(self, *a, **k): pass
    def __getattr__(self, k): return Any()
    def __call__(self, *a, **k): return Any()
mod("rclpy", init=lambda **k: None, create_node=Any, ok=lambda: True)
mod("rclpy.node", Node=type("Node", (), {})); mod("rclpy.parameter", Parameter=Any); mod("rclpy.executors", SingleThreadedExecutor=Any)
mod("rclpy.clock", Clock=Any, ClockType=Any); mod("rclpy.time", Time=Any); mod("rclpy.signals", SignalHandlerOptions=None)
mod("sensor_msgs"); mod("sensor_msgs.msg", Image=Any, CameraInfo=Any, JointState=Any, LaserScan=Any)
mod("geometry_msgs"); mod("geometry_msgs.msg", Twist=Twist); mod("nav_msgs"); mod("nav_msgs.msg", Odometry=Any)
mod("servo_controller_msgs"); mod("servo_controller_msgs.msg", ServosPosition=Any, ServoPosition=Any)
mod("kinematics_msgs"); mod("kinematics_msgs.srv", SetRobotPose=Any); mod("tf2_ros", Buffer=Any, TransformListener=Any)
sys.path[:0] = [MISSION, PERC]
import numpy as np
spec = importlib.util.spec_from_file_location("mission", FILE); M = importlib.util.module_from_spec(spec); spec.loader.exec_module(M)
G = M.G
M.V_TRACK = 0.12 * 0.75; M.REAL = True

class Done(Exception): pass
class FakeVision:
    def __init__(s): s.latest = None; s.latest_raw = None; s.on = False
    def start_new(s): s.latest, s.on = None, True
    def stop_new(s): s.on = False
class FakeN:
    def __init__(s, cube_true, lane_w=0.37):
        s.t0 = time.time(); s.pos = (0.0, 0.0); s.yaw = 0.0; s.true = [0.0, 0.0]; s.v = (0.0, 0.0); s.tv = time.monotonic()
        s.lane_o = (0.0, 0.0, 0.0, lane_w); s.rec = None; s.vision = FakeVision(); s.P = list(M.BOOT); s.P_from = list(M.BOOT)
        s.move = (-1, -1); s.cube_true = cube_true; s.aims = []; s.cmd = types.SimpleNamespace(publish=s.publish); s.log = []
        s.alive = True; threading.Thread(target=s.cam, daemon=True).start()
    def now(s): return time.time()
    def integ(s):
        t = time.monotonic(); dt = t - s.tv; s.tv = t
        s.pos = (s.pos[0] + s.v[0] * dt, s.pos[1] + s.v[1] * dt)                      # odometry counts commands
        s.true = [s.true[0] + UNDER * s.v[0] * dt, s.true[1] + UNDER * s.v[1] * dt]   # the real robot travels less
    def publish(s, t): s.integ(); s.v = (t.linear.x, t.linear.y)
    def stop(s): s.integ(); s.v = (0.0, 0.0)
    def pulses(s): return list(s.P)
    def send_nb(s, pulses=None, grip=None, dur=0.3):
        if pulses: s.P_from, s.P, s.move = list(s.P), list(pulses), (s.now(), s.now() + dur); s.aims.append((round(s.now() - s.t0, 2), round(dur, 2)))
    def aim(s, pt): raise Done()
    def look(s): raise Done()
    def boot_pose(s, dur=1.2): pass
    def cam(s):                                             # fake camera + vision thread: one result per PERIOD, DELAY late
        while s.alive:
            time.sleep(PERIOD)
            if not s.vision.on: continue
            s.integ(); st = s.now(); pose_f = (s.pos[0], s.pos[1], 0.0); true = list(s.true); P, mv = list(s.P), s.move
            rel = np.array([s.cube_true[0] - true[0], s.cube_true[1] - true[1], -0.039])
            c, R = G.cam_pose(P); v = rel - c; off = math.degrees(math.acos(float(np.dot(-R[:, 2], v)) / np.linalg.norm(v)))
            moving = mv[0] <= st <= mv[1] + 0.15           # the real arm is still moving / settling
            cubes = []
            if off < 22 or moving:
                p = rel + (np.array([0.01, -0.01, 0.07]) if moving else np.random.normal(0, 0.003, 3) * [1, 1, 0.3])
                cubes = [dict(color="green", pos=[float(p[0]), float(p[1]), float(p[2])], heading_out_deg=None)]
            def deliver(st=st, pose_f=pose_f, cubes=cubes, off=off, moving=moving):
                time.sleep(DELAY); s.vision.latest = (st, pose_f, ({}, cubes, None)); s.log.append((round(st - s.t0, 2), moving, round(off, 1)))
            threading.Thread(target=deliver, daemon=True).start()

def run(cube_true, est_err):
    n = FakeN(cube_true); marks = []
    cube_o = np.array([cube_true[0] + est_err[0], cube_true[1] + est_err[1]])
    try:
        M.track_pick(n, None, "green", cube_o, -0.039, lambda st, note="": marks.append(note))
    except Done: pass
    n.alive = False; n.integ()
    gx = cube_true[0] - M.GRASP_X
    lim = M.lane_limit(n); gy = max(-lim, min(lim, cube_true[1]))
    left_true = math.hypot(gx - n.true[0], gy - n.true[1])
    print("  cube (%.2f, %+.2f), first estimate off by (%+.3f, %+.3f): %s" % (cube_true[0], cube_true[1], est_err[0], est_err[1], marks[-1] if marks else "NO MARK"))
    print("     TRUE distance to the pick spot at the stop: %.3f m | re-aims (t, dur): %s | frames (t, arm moving, off-axis deg): %s" % (left_true, n.aims, n.log))
print("%s  delay %.1f s, frame period %.1f s" % (FILE.split("/")[-1], DELAY, PERIOD))
np.random.seed(1)
for cube, e in (((0.55, 0.25), (-0.05, -0.035)), ((0.68, -0.15), (-0.048, -0.008)), ((0.35, -0.12), (0.0, 0.0))):
    run(cube, e)
