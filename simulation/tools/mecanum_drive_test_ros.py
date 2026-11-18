#!/usr/bin/env python3
"""
mecanum_drive_test_ros.py - test all mecanum motions through ROS 2 only.

Publishes controller/cmd_vel (the real LanderPi's command topic) and checks the result on odom.
  Simulation: Isaac Sim graph (odom = ground truth) + mecanum_bridge.py
  Real robot: Hiwonder's driver; check which odometry topic it publishes and set ODOM_TOPIC (not verified yet)

Moves (MOVE_S each): forward, backward, strafe left/right, 4 diagonals, rotate CCW/CW -> PASS/FAIL table.
Timing: MOVE_S / PAUSE_S are measured in SIMULATION time (/clock, use_sim_time), because Isaac Sim can run slower
than real time (measured RTF 0.25 on the laptop). On the real robot there is no /clock -> run with --wall.
Run (WSL):  RUST_LOG=off python3 mecanum_drive_test_ros.py          (simulation)
            RUST_LOG=off python3 mecanum_drive_test_ros.py --wall   (real robot)
"""
import math, sys, threading, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.executors import SingleThreadedExecutor
from rclpy.clock import Clock, ClockType
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

ODOM_TOPIC = "odom"
USE_SIM_TIME = "--wall" not in sys.argv
V, VY, W = 0.15, 0.15, 0.8                 # m/s, m/s, rad/s
MOVE_S, PAUSE_S, RATE = 2.5, 1.0, 20.0
TESTS = [  # name, vx, vy, w, expected
    ("forward",         V,   0,  0, ("move", 0)),
    ("backward",       -V,   0,  0, ("move", 180)),
    ("strafe left",     0,  VY,  0, ("move", 90)),
    ("strafe right",    0, -VY,  0, ("move", -90)),
    ("diag fwd-left",   V,  VY,  0, ("move", 45)),
    ("diag fwd-right",  V, -VY,  0, ("move", -45)),
    ("diag back-left", -V,  VY,  0, ("move", 135)),
    ("diag back-right",-V, -VY,  0, ("move", -135)),
    ("rotate CCW",      0,   0,  W, ("turn", +1)),
    ("rotate CW",       0,   0, -W, ("turn", -1)),
]


class DriveTest(Node):
    def __init__(self):
        super().__init__("mecanum_drive_test",
                         parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, USE_SIM_TIME)])
        self.pub = self.create_publisher(Twist, "controller/cmd_vel", 10)
        self.create_subscription(Odometry, ODOM_TOPIC, self.on_odom, 10)
        self.pose = None
        self.cmd = Twist()
        self.create_timer(1.0 / RATE, lambda: self.pub.publish(self.cmd),
                          clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, yaw)

    def set(self, vx, vy, w):
        t = Twist(); t.linear.x, t.linear.y, t.angular.z = float(vx), float(vy), float(w); self.cmd = t

    def wait(self, seconds):
        """Sleep for `seconds` of node time (simulation time with use_sim_time, wall time with --wall)."""
        t0 = self.get_clock().now()
        while (self.get_clock().now() - t0).nanoseconds * 1e-9 < seconds:
            time.sleep(0.01)


def main():
    rclpy.init()
    n = DriveTest(); ex = SingleThreadedExecutor(); ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    results = []
    try:
        t0 = time.monotonic()
        while n.pose is None or (USE_SIM_TIME and n.get_clock().now().nanoseconds == 0):
            if time.monotonic() - t0 > 10:
                print("no %s%s received - is the simulation playing and the graph created?" % (
                    ODOM_TOPIC, " or /clock" if USE_SIM_TIME else "")); return
            time.sleep(0.1)
        print("timing in %s time" % ("SIMULATION" if USE_SIM_TIME else "WALL"))
        for name, vx, vy, w, exp in TESTS:
            n.set(0, 0, 0); n.wait(PAUSE_S)
            x0, y0, a0 = n.pose
            print("-> %s" % name)
            n.set(vx, vy, w); n.wait(MOVE_S); n.set(0, 0, 0); n.wait(0.3)
            x1, y1, a1 = n.pose
            dx, dy = x1 - x0, y1 - y0
            fx = dx * math.cos(a0) + dy * math.sin(a0)
            fy = -dx * math.sin(a0) + dy * math.cos(a0)
            dyaw = math.degrees((a1 - a0 + math.pi) % (2 * math.pi) - math.pi)
            dist = math.hypot(fx, fy); want = math.hypot(vx, vy) * MOVE_S
            if exp[0] == "move":
                ang = math.degrees(math.atan2(fy, fx)); err = abs((ang - exp[1] + 180) % 360 - 180)
                ok = dist > 0.4 * want and err < 25 and abs(dyaw) < 20
                detail = "moved %.3f m (cmd %.3f) at %+.0f deg (want %+d, err %.0f), yaw %+.0f deg" % (
                    dist, want, ang, exp[1], err, dyaw)
            else:
                want_deg = math.degrees(abs(w) * MOVE_S)
                ok = dyaw * exp[1] > 0.4 * want_deg and dist < 0.05
                detail = "turned %+.0f deg (cmd %+.0f), drifted %.3f m" % (dyaw, exp[1] * want_deg, dist)
            results.append((name, ok, detail)); print("   %s  %s" % ("PASS" if ok else "FAIL", detail))
    except KeyboardInterrupt:
        pass
    finally:
        n.set(0, 0, 0); time.sleep(0.3)
        print("\n==== mecanum drive test (ROS 2) ====")
        for name, ok, detail in results:
            print("%-16s %s  %s" % (name, "PASS" if ok else "FAIL", detail))
        print("passed %d / %d" % (sum(r[1] for r in results), len(results)))
        ex.shutdown(); n.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
