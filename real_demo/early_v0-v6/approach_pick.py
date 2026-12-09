#!/usr/bin/env python3
"""
approach_pick.py - LanderPi: drive up to a coloured cube using the arm camera, then (optionally) replay the taught pick.
THIS SCRIPT MOVES THE WHEELS. Robot on the FLOOR (never on a table), clear space ahead, one person at the power switch.
NOT previewed in sim.

How it works ("step and look", not continuous driving):
  1. look   camera estimate of the cube (arm at home, robot standing still)
  2. step   drive a short, slow move toward the "stop here" target, stop, look again; repeat until within --tol
  3. roll   drive the last --advance metres forward without looking (the grasp spot is below the camera's view)
  4. pick   with --pick: above -> grasp -> close -> above -> home (poses from ~/poses.json, taught with jog.py)

Targets measured 2026-11-17 (blue 30 mm cube slid 10 cm forward from the taught grasp spot): x 0.2637, y -0.0078 m in
base_footprint. They are only valid for the taught grasp in ~/poses.json and the arm's home pose.

  python3 approach_pick.py --wheel-test x     # FIRST: 5 cm forward, prints what the odometry says. Watch the robot.
  python3 approach_pick.py --wheel-test y     # then: 5 cm to the LEFT (mecanum strafe)
  python3 approach_pick.py --look             # no motion: where is the cube, how far from the target
  python3 approach_pick.py                    # approach + last roll, asking before every move
  python3 approach_pick.py --pick             # the same, then the pick (asks before every arm move)

Safety built in: asks before each move (unless --auto); 0.05 m/s; one step <= --step-max; stops if the cube is lost,
if the error GROWS after a step (wrong direction), if the odometry does not change while driving, after --max-steps,
or after 0.8 m in total. Every move ends with explicit zero-speed commands, also on Ctrl+C or an error.
Assumed, to be confirmed by the wheel tests: /controller/cmd_vel linear.x + = forward, linear.y + = left; /odom in metres.
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))            # ~/ : jog.py, servo_check.py
from estimate import estimate  # noqa: E402
from estimate_once import NS, img_to_np, quat_to_T, to_optical  # noqa: E402

BASE = "base_footprint"
MAX_TOTAL = 0.8          # m, total driving allowed in one run
POSE_FILE = os.path.join(os.path.dirname(HERE), "poses.json")
GRIP_OPEN, GRIP_HOLD = 201.0, 400.0      # pulses; 400 held the 30 mm cube on 2026-11-16 (gap 12)


def _sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class Bot(Node):
    def __init__(self):
        super().__init__("approach_pick")
        self.rgb = self.depth = self.info = self.odom = None
        self.create_subscription(Image, NS + "/rgb0/image", lambda m: setattr(self, "rgb", m), 2)
        self.create_subscription(Image, NS + "/depth0/image_raw", lambda m: setattr(self, "depth", m), 2)
        self.create_subscription(CameraInfo, NS + "/depth0/camera_info", lambda m: setattr(self, "info", m), 2)
        self.create_subscription(Odometry, "/odom", lambda m: setattr(self, "odom", m), 10)
        self.cmd = self.create_publisher(Twist, "/controller/cmd_vel", 1)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.total = 0.0

    def spin(self, seconds):
        t0 = time.time()
        while time.time() - t0 < seconds:
            rclpy.spin_once(self, timeout_sec=0.05)

    def stop(self):
        for _ in range(6):
            self.cmd.publish(Twist())
            time.sleep(0.03)

    def xy(self):
        p = self.odom.pose.pose.position
        return p.x, p.y

    def move(self, dx, dy, v):
        """Drive dx forward / dy left (m, robot frame) at speed v, stopping on the odometry distance. Returns metres."""
        dist = math.hypot(dx, dy)
        if dist < 0.002:
            return 0.0
        if self.total + dist > MAX_TOTAL:
            raise RuntimeError(f"total driving would pass {MAX_TOTAL} m - stopped")
        self.odom = None
        t0 = time.time()
        while self.odom is None and time.time() - t0 < 3.0:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.odom is None:
            raise RuntimeError("no /odom message - not driving")
        if self.cmd.get_subscription_count() == 0:
            raise RuntimeError("nothing listens on /controller/cmd_vel - not driving")
        x0, y0 = self.xy()
        tw = Twist()
        tw.linear.x, tw.linear.y = v * dx / dist, v * dy / dist
        limit = dist / v * 1.6 + 0.6
        gone, t0, last = 0.0, time.time(), 0.0
        try:
            while time.time() - t0 < limit:
                if time.time() - last >= 0.05:
                    self.cmd.publish(tw)
                    last = time.time()
                rclpy.spin_once(self, timeout_sec=0.02)
                x, y = self.xy()
                gone = math.hypot(x - x0, y - y0)
                if gone >= dist - 0.003:
                    break
                if time.time() - t0 > 1.5 and gone < 0.003:
                    raise RuntimeError("commanded for 1.5 s but the odometry did not change - wheels blocked, another "
                                       "program holding the base, or odometry not working")
        finally:
            self.stop()
        self.total += gone
        return gone

    def look(self, color, timeout=8.0):
        """Fresh camera estimate with the robot standing still -> (x, y) of the cube in base_footprint, or None."""
        self.spin(0.7)                                   # settle + let frames taken while moving drain away
        self.rgb = self.depth = None
        t0 = time.time()
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            rgb, depth, info = self.rgb, self.depth, self.info
            if rgb is None or depth is None or info is None:
                continue
            if abs(_sec(rgb.header.stamp) - _sec(depth.header.stamp)) > 0.2:
                continue
            try:
                tr = self.tf.lookup_transform(BASE, depth.header.frame_id, Time())
            except Exception:  # noqa: BLE001
                continue
            T, _ = to_optical(quat_to_T(tr.transform.translation, tr.transform.rotation), "auto")
            objs = estimate(img_to_np(rgb), img_to_np(depth), np.array(info.k, float).reshape(3, 3), T, depth.encoding,
                            colors=[color])
            return (objs[0]["pos_b"][0], objs[0]["pos_b"][1]) if objs else None
        raise RuntimeError("no usable camera frame within 8 s")


def ask(auto, text):
    if auto:
        print("   " + text + " -> auto")
        return True
    return input("   " + text + " [Enter = go, anything else = stop] ").strip() == ""


def approach(bot, a):
    prev = None
    for k in range(a.max_steps):
        pos = bot.look(a.color)
        if pos is None:
            print(f"[{k}] no {a.color} cube seen - stopped")
            return False
        ex, ey = pos[0] - a.target_x, pos[1] - a.target_y
        err = math.hypot(ex, ey)
        print(f"[{k}] cube at x {pos[0]:.3f} y {pos[1]:+.3f} | to go: forward {ex * 100:+.1f} cm, left {ey * 100:+.1f} cm")
        if abs(ex) < a.tol and abs(ey) < a.tol:
            print("    at the stop-here target")
            return True
        if prev is not None and err > prev + 0.008:
            print("    the error GREW after the last step - a direction is wrong or the cube moved. Stopped.")
            return False
        prev = err
        dx = float(np.clip(ex, -a.step_max, a.step_max)) if abs(ex) >= 0.6 * a.tol else 0.0
        dy = float(np.clip(ey, -a.step_max, a.step_max)) if abs(ey) >= 0.6 * a.tol else 0.0
        if not ask(a.auto, f"drive forward {dx * 100:+.1f} cm, left {dy * 100:+.1f} cm?"):
            return False
        v = a.speed if math.hypot(dx, dy) > 0.02 else 0.6 * a.speed
        gone = bot.move(dx, dy, v)
        print(f"    odometry: moved {gone * 100:.1f} cm")
    print("too many steps - stopped")
    return False


def pick(bot, a):
    import jog                                            # ~/jog.py: send, report, HOME, SPEED
    from servo_check import Reader
    from servo_controller_msgs.msg import ServosPosition
    with open(POSE_FILE) as f:
        poses = {k: {int(i): float(p) for i, p in v.items()} for k, v in json.load(f).items()}
    for need in ("above", "grasp"):
        if need not in poses:
            raise RuntimeError(f"pose '{need}' missing in {POSE_FILE}")
    rd = Reader(bot, False)
    pub = bot.create_publisher(ServosPosition, "/servo_controller", 1)
    t0 = time.time()
    while pub.get_subscription_count() == 0 and time.time() - t0 < 10.0:
        rclpy.spin_once(bot, timeout_sec=0.1)
    if pub.get_subscription_count() == 0:
        raise RuntimeError("no subscriber on /servo_controller - arm not moved")
    cmd = {}
    for i in jog.ARM + [jog.GRIP]:
        p, _ = rd.read(i)
        if p is None:
            raise RuntimeError(f"servo {i} gave no position - arm not moved")
        cmd[i] = float(round(p))

    def arm(name, tgt):
        far = max(abs(tgt[i] - cmd[i]) for i in jog.ARM)
        dur = max(2.0, far / jog.SPEED)
        if not ask(a.auto, f"arm -> {name} over {dur:.1f} s?"):
            raise KeyboardInterrupt
        jog.send(pub, tgt, dur)
        time.sleep(dur + 0.7)
        cmd.update(tgt)
        if jog.report(rd, cmd, jog.ARM) and not ask(False, "stop rule above (far from command / hot). Continue anyway?"):
            raise KeyboardInterrupt

    def grip(name, v):
        dur = max(1.0, abs(v - cmd[jog.GRIP]) / jog.SPEED)
        if not ask(a.auto, f"gripper -> {name} ({v:.0f}) over {dur:.1f} s?"):
            raise KeyboardInterrupt
        jog.send(pub, {jog.GRIP: v}, dur)
        time.sleep(dur + 0.7)
        cmd[jog.GRIP] = v
        jog.report(rd, cmd, [jog.GRIP])                   # a gap of about 12 = holding the cube; near 0 = nothing held

    grip("open", GRIP_OPEN)
    arm("above", poses["above"])
    arm("grasp", poses["grasp"])
    grip("hold", GRIP_HOLD)
    arm("above", poses["above"])
    arm("home", dict(jog.HOME))
    print("pick sequence done. The gripper is still holding: open it with jog.py ('grip 201') over a soft surface.")


def main():
    ap = argparse.ArgumentParser(description="LanderPi: camera approach to a cube, last blind roll, optional taught pick")
    ap.add_argument("--color", default="blue")
    ap.add_argument("--target-x", type=float, default=0.2637, help="stop-here target, m forward (base_footprint)")
    ap.add_argument("--target-y", type=float, default=-0.0078, help="stop-here target, m left")
    ap.add_argument("--advance", type=float, default=0.10, help="last roll forward without looking, m")
    ap.add_argument("--tol", type=float, default=0.008, help="m, accepted distance from the target per axis")
    ap.add_argument("--step-max", type=float, default=0.05, help="m, longest single move")
    ap.add_argument("--speed", type=float, default=0.05, help="m/s")
    ap.add_argument("--max-steps", type=int, default=20)
    ap.add_argument("--auto", action="store_true", help="do not ask before each move")
    ap.add_argument("--look", action="store_true", help="no motion: print where the cube is")
    ap.add_argument("--wheel-test", choices=("x", "y"), help="5 cm forward (x) or 5 cm left (y), then report")
    ap.add_argument("--pick", action="store_true", help="after the approach, replay the taught pick")
    a = ap.parse_args()
    if not 0.0 < a.speed <= 0.10 or not 0.0 < a.step_max <= 0.10 or not 0.0 <= a.advance <= 0.20:
        sys.exit("limits: speed <= 0.10 m/s, step-max <= 0.10 m, advance <= 0.20 m")

    rclpy.init()
    bot = Bot()
    try:
        if a.look:
            pos = bot.look(a.color)
            if pos is None:
                print(f"no {a.color} cube seen")
            else:
                print(f"cube at x {pos[0]:.3f} y {pos[1]:+.3f} | to the target: forward {(pos[0] - a.target_x) * 100:+.1f} cm, "
                      f"left {(pos[1] - a.target_y) * 100:+.1f} cm")
        elif a.wheel_test:
            d = (0.05, 0.0) if a.wheel_test == "x" else (0.0, 0.05)
            what = "FORWARD" if a.wheel_test == "x" else "to the LEFT (sideways)"
            if ask(False, f"wheel test: 5 cm {what} at {a.speed} m/s. Floor clear?"):
                gone = bot.move(d[0], d[1], a.speed)
                print(f"odometry says {gone * 100:.1f} cm. Did the robot really move about 5 cm {what}, and stop?")
        else:
            if approach(bot, a):
                if a.advance > 0 and ask(a.auto, f"last roll: forward {a.advance * 100:.0f} cm without looking?"):
                    gone = bot.move(a.advance, 0.0, a.speed)
                    print(f"    odometry: moved {gone * 100:.1f} cm")
                    if a.pick:
                        pick(bot, a)
                    else:
                        print("in position. Pick by hand with jog.py (go above, go grasp, grip 400, go above, go home) "
                              "or run again with --pick from farther back.")
    except KeyboardInterrupt:
        print("\nstopped by the operator")
    except RuntimeError as e:
        print(f"\n!! {e}")
    finally:
        bot.stop()
        bot.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass


if __name__ == "__main__":
    main()
