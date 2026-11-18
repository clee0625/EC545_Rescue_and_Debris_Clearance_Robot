#!/usr/bin/env python3
"""
drive_diag.py - read-only diagnosis for the LanderPi drive (Isaac Sim + mecanum_bridge.py running).

Drives forward at 0.15 m/s for 3 s (wall time) via controller/cmd_vel, then stops and reports:
  1. real-time factor  = sim time elapsed (/clock) / wall time elapsed
  2. wheel speeds      = mean |velocity| of each wheel from /joint_states vs commanded 4.615 rad/s
  3. slip check        = odom distance vs (mean wheel speed * R * sim time)
Run (WSL):  RUST_LOG=off python3 drive_diag.py
"""
import math, threading, time
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.clock import Clock, ClockType
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from rosgraph_msgs.msg import Clock as ClockMsg

VX, DRIVE_S = 0.15, 3.0
R = 0.065 / 2.0
WHEELS = ["wheel_left_front_joint", "wheel_left_back_joint", "wheel_right_front_joint", "wheel_right_back_joint"]


class Diag(Node):
    def __init__(self):
        super().__init__("drive_diag")
        self.pub = self.create_publisher(Twist, "controller/cmd_vel", 10)
        self.create_subscription(Odometry, "odom", self.on_odom, 10)
        self.create_subscription(JointState, "joint_states", self.on_js, 10)
        self.create_subscription(ClockMsg, "clock", self.on_clock, 10)
        self.cmd = Twist()
        self.pos = None
        self.sim_t = None
        self.recording = False
        self.samples = {w: [] for w in WHEELS}
        self.create_timer(0.05, lambda: self.pub.publish(self.cmd), clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_odom(self, m):
        self.pos = (m.pose.pose.position.x, m.pose.pose.position.y)

    def on_clock(self, m):
        self.sim_t = m.clock.sec + m.clock.nanosec * 1e-9

    def on_js(self, m):
        if not self.recording or not m.velocity:
            return
        for name, v in zip(m.name, m.velocity):
            if name in self.samples:
                self.samples[name].append(abs(v))


def main():
    rclpy.init()
    n = Diag(); ex = SingleThreadedExecutor(); ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        t0 = time.monotonic()
        while n.pos is None or n.sim_t is None:
            if time.monotonic() - t0 > 10:
                print("missing /odom or /clock - is the simulation playing?"); return
            time.sleep(0.1)
        time.sleep(1.0)
        p0, s0, w0 = n.pos, n.sim_t, time.monotonic()
        t = Twist(); t.linear.x = VX; n.cmd = t
        time.sleep(0.5); n.recording = True          # skip the spin-up for the wheel-speed average
        time.sleep(DRIVE_S - 0.5)
        n.recording = False
        p1, s1, w1 = n.pos, n.sim_t, time.monotonic()
        n.cmd = Twist(); time.sleep(0.5)

        wall, sim = w1 - w0, s1 - s0
        dist = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        print("1. real-time factor: sim %.2f s / wall %.2f s = %.2f" % (sim, wall, sim / wall if wall else float("nan")))
        means = []
        print("2. wheel speed (commanded %.3f rad/s):" % (VX / R))
        for w in WHEELS:
            s = n.samples[w]
            if s:
                means.append(sum(s) / len(s))
                print("   %-24s mean %.3f rad/s (%d samples)" % (w, means[-1], len(s)))
            else:
                print("   %-24s no joint_states velocity received" % w)
        if means:
            wm = sum(means) / len(means)
            expect = wm * R * sim
            print("3. distance %.3f m | wheel speed x R x sim time = %.3f m | ratio %.2f (1.0 = no slip)" % (
                dist, expect, dist / expect if expect else float("nan")))
        print("   ideal distance for %.2f s of wall time at %.2f m/s = %.3f m" % (wall, VX, VX * wall))
    finally:
        n.cmd = Twist(); time.sleep(0.3)
        ex.shutdown(); n.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
