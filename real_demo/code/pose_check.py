#!/usr/bin/env python3
"""pose_check.py - move the REAL arm through the two sideways place poses the mission uses (HARDWARE_TEST Phase 3).
Asks before every move (Enter), 3 s per move: right place-above pose -> boot -> left place-above pose -> boot.
Pulses from the sim log (2026-11-19); passed on the real arm 2026-11-20 (gripper clear of chassis and wheels).
Arm only: never commands the wheels.   Run in the container:  python3 pose_check.py
"""
import time

import rclpy
from servo_controller_msgs.msg import ServosPosition, ServoPosition

POSES = ([123, 217, 437, 136, 500], [500, 730, 130, 100, 500], [869, 208, 439, 138, 500], [500, 730, 130, 100, 500])

rclpy.init()
n = rclpy.create_node("pose_check")
pub = n.create_publisher(ServosPosition, "/servo_controller", 1)
time.sleep(1.0)


def go(p, d):
    m = ServosPosition()
    m.duration = float(d)
    m.position_unit = "pulse"
    m.position = [ServoPosition(id=i + 1, position=float(v)) for i, v in enumerate(p)]
    pub.publish(m)
    time.sleep(d + 0.5)


for pose in POSES:
    input("Enter = move to %s (Ctrl+C to stop) " % pose)
    go(pose, 3.0)
