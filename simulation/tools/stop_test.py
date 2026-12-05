#!/usr/bin/env python3
"""
stop_test.py - how far does the simulated LanderPi travel after a stop command? (Isaac Sim playing + landerpi_sim.launch.py)

Drives forward at VX for DRIVE_S of SIMULATION time via controller/cmd_vel, sends zero, and splits what follows:
  reaction  zero sent -> wheels begin to slow    (command path: this script -> bridge (30 Hz) -> Isaac Sim)
  braking   wheels slowing -> wheels stopped     (wheel drives: damping / max force)
  sliding   wheels stopped -> base at rest       (wheel-floor friction)
Distances come from odom (ground truth of the base in the sim), times from sim time (/clock and the message stamps).
Same pattern as drive_diag.py. Needs about 0.5 m of free floor ahead of the robot (DRIVE_S).
Run (WSL terminal 3):  RUST_LOG=off python3 stop_test.py          (0.20 m/s)
                       RUST_LOG=off python3 stop_test.py 0.25     (another speed, m/s)
"""
import math, sys, threading, time
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.clock import Clock, ClockType
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from rosgraph_msgs.msg import Clock as ClockMsg

DRIVE_S = 1.5          # s of sim time at speed before the stop (0.30 m at 0.20 m/s: ends before the arena's first blocks)
SETTLE_S = 2.0         # s of sim time recorded after the stop
REST_TOL = 0.0005      # m: "at rest" = within this of the final position
R = 0.065 / 2.0
WHEELS = ["wheel_left_front_joint", "wheel_left_back_joint", "wheel_right_front_joint", "wheel_right_back_joint"]


def analyse(odom, wheels, t_cmd):
    """odom [(t, x, y)], wheels [(t, mean |rad/s|)], t_cmd = sim time the zero was sent -> times (s after t_cmd) and
    distances (m). Wheel entries are None when there are no wheel samples."""
    def pos(t):
        for (ta, xa, ya), (tb, xb, yb) in zip(odom, odom[1:]):
            if ta <= t <= tb:
                f = (t - ta) / (tb - ta) if tb > ta else 0.0
                return (xa + f * (xb - xa), ya + f * (yb - ya))
        return odom[-1][1:] if t > odom[-1][0] else odom[0][1:]

    def d(a, b):
        return math.hypot(a[0] - b[0], a[1] - b[1])

    end = odom[-1][1:]
    out = {"v0": d(pos(t_cmd - 1.0), pos(t_cmd)) / 1.0, "total": d(pos(t_cmd), end)}
    moving = [t for t, x, y in odom if t >= t_cmd and d((x, y), end) > REST_TOL]
    out["t_rest"] = (max(moving) - t_cmd) if moving else 0.0
    out.update(w0=None, t_slow=None, t_lock=None)
    before = [w for t, w in wheels if t_cmd - 1.0 <= t <= t_cmd]
    if before:
        w0 = sum(before) / len(before)
        after = [(t, w) for t, w in wheels if t >= t_cmd - 0.1]

        def cross(thr):                               # sim time the wheel speed first falls through thr (interpolated)
            for (ta, wa), (tb, wb) in zip(after, after[1:]):
                if tb > t_cmd and wb < thr:
                    return ta + (wa - thr) / (wa - wb) * (tb - ta) if wa > thr else tb
            return None
        t_slow, t_lock = cross(0.9 * w0), cross(0.05 * w0)
        out["w0"] = w0
        out["dt_wheels"] = (after[-1][0] - after[0][0]) / (len(after) - 1) if len(after) > 1 else None
        if t_slow is not None and t_lock is not None:
            out.update(t_slow=t_slow - t_cmd, t_lock=t_lock - t_cmd, d_react=d(pos(t_cmd), pos(t_slow)),
                       d_brake=d(pos(t_slow), pos(t_lock)), d_slide=d(pos(t_lock), end))
    return out


class StopTest(Node):
    def __init__(self):
        super().__init__("stop_test")
        self.pub = self.create_publisher(Twist, "controller/cmd_vel", 10)
        self.create_subscription(Odometry, "odom", self.on_odom, 50)
        self.create_subscription(JointState, "joint_states", self.on_js, 50)
        self.create_subscription(ClockMsg, "clock", self.on_clock, 10)
        self.cmd = Twist()
        self.sim_t = None
        self.odom, self.wheels = [], []
        self.create_timer(0.05, lambda: self.pub.publish(self.cmd), clock=Clock(clock_type=ClockType.STEADY_TIME))

    def stamp(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        return t if t > 0 else self.sim_t            # no stamp -> the latest /clock

    def on_odom(self, m):
        if self.sim_t is not None:
            self.odom.append((self.stamp(m), m.pose.pose.position.x, m.pose.pose.position.y))

    def on_clock(self, m):
        self.sim_t = m.clock.sec + m.clock.nanosec * 1e-9

    def on_js(self, m):
        v = [abs(x) for name, x in zip(m.name, m.velocity) if name in WHEELS]
        if v and self.sim_t is not None:
            self.wheels.append((self.stamp(m), sum(v) / len(v)))

    def wait_sim(self, t_end):
        w0 = time.monotonic()
        while self.sim_t < t_end:
            if time.monotonic() - w0 > 120:
                raise RuntimeError("sim time is not advancing - is the simulation playing?")
            time.sleep(0.005)


def main():
    vx = float(sys.argv[1]) if len(sys.argv) > 1 else 0.20
    rclpy.init()
    n = StopTest(); ex = SingleThreadedExecutor(); ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        t0 = time.monotonic()
        while not n.odom or n.sim_t is None:
            if time.monotonic() - t0 > 10:
                print("missing /odom or /clock - is the simulation playing?"); return
            time.sleep(0.1)
        time.sleep(1.0)
        s0, w0 = n.sim_t, time.monotonic()
        t = Twist(); t.linear.x = vx; n.cmd = t
        n.wait_sim(s0 + DRIVE_S)
        n.cmd = Twist(); n.pub.publish(n.cmd)         # the zero goes out now, then again every 50 ms
        t_cmd, wc = n.sim_t, time.monotonic()
        n.wait_sim(t_cmd + SETTLE_S)
        w1 = time.monotonic()
        r = analyse(list(n.odom), list(n.wheels), t_cmd)
        rtf = (n.sim_t - s0) / (w1 - w0)
        print("stop test, forward %.2f m/s for %.1f s of sim time" % (vx, DRIVE_S))
        print("1. real-time factor %.2f (1 s in the sim takes %.1f s on screen)" % (rtf, 1.0 / rtf if rtf else float("nan")))
        print("2. before the stop: base %.3f m/s%s" % (r["v0"], "" if r["w0"] is None else
              " | wheels %.2f rad/s (commanded %.2f)" % (r["w0"], vx / R)))
        print("3. after the zero command: %.1f mm, at rest after %.2f s of sim time (%.1f s on screen)" % (
            1000 * r["total"], r["t_rest"], r["t_rest"] / rtf if rtf else float("nan")))
        if r["t_slow"] is None:
            print("   the wheel speeds on joint_states show no clear stop: the travel cannot be split into parts")
        else:
            print("   split below from wheel speeds sampled every %.0f ms of sim time (= %.1f mm at this speed)" % (
                1000 * r["dt_wheels"], 1000 * r["dt_wheels"] * r["v0"]))
            parts = [("reaction (wheels still at speed)", r["t_slow"], r["d_react"]),
                     ("braking (wheels slowing)", r["t_lock"] - r["t_slow"], r["d_brake"]),
                     ("sliding (wheels stopped)", max(0.0, r["t_rest"] - r["t_lock"]), r["d_slide"])]
            for name, dt, dist in parts:
                print("   %-34s %5.2f s  %6.1f mm" % (name, dt, 1000 * dist))
            big = max(parts, key=lambda p: p[2])[0].split(" ")[0]
            if r["total"] < 0.005:
                print("4. under 5 mm: the base stops almost at once; what looks like coasting is the slow display (line 1)")
            else:
                print("4. largest part: %s -> %s" % (big, {
                    "reaction": "the command path (script -> bridge -> sim), not the drives: gains will not change it",
                    "braking": "the wheels take time to stop: the wheel drives' max force (1.0 in LanderPi.usd) limits it",
                    "sliding": "the wheels are stopped and the base slides: wheel / floor friction (1.0 / 0.8) limits it"}[big]))
    finally:
        n.cmd = Twist(); time.sleep(0.3)
        ex.shutdown(); n.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
