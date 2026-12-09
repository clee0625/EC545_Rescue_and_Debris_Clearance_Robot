#!/usr/bin/env python3
"""speed_test.py - find the slowest forward speed at which the REAL wheels actually move (2026-11-20: at --speed 0.5
the mission commanded ~0.06-0.08 m/s, the wheels stalled on a 7.25 V battery while /odom kept counting, because
Hiwonder's odom_raw integrates the COMMANDED velocity). Drives forward 1.5 s at each speed, asking before each.
MOVES THE WHEELS: robot on the floor, ~1 m clear in front (all five drive at most ~75 cm), one person at the switch.
Run in the container:  python3 speed_test.py     Note the battery (mV) too: the result depends on it.
"""
import time

import rclpy
from geometry_msgs.msg import Twist

SPEEDS = (0.05, 0.08, 0.10, 0.12, 0.15)   # m/s

rclpy.init()
n = rclpy.create_node("speed_test")
pub = n.create_publisher(Twist, "/controller/cmd_vel", 1)
time.sleep(1.0)
try:
    for v in SPEEDS:
        input("Enter = drive forward at %.2f m/s for 1.5 s (Ctrl+C to stop) " % v)
        t = Twist()
        t.linear.x = v
        t0 = time.time()
        while time.time() - t0 < 1.5:
            pub.publish(t)
            time.sleep(0.05)
        for _ in range(5):
            pub.publish(Twist())
            time.sleep(0.05)
finally:
    for _ in range(5):
        pub.publish(Twist())
        time.sleep(0.05)
