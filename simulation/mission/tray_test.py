#!/usr/bin/env python3
"""
tray_test.py - put the cube that the gripper is holding (after fast_grab.py) on the robot's own tray.
Run right after a successful fast_grab.py (the bridge keeps the arm holding the cube):
  source ~/hiwonder_msgs_ws/install/setup.bash ; python3 tray_test.py
Watch for: the camera / held cube hitting the chassis on the swing back, and whether the cube stays upright.
"""
import threading, time
import rclpy
from rclpy.executors import SingleThreadedExecutor
import survey_lidar as S
import pick as PK

rclpy.init()
n = S.Survey(); ex = SingleThreadedExecutor(); ex.add_node(n)
threading.Thread(target=ex.spin, daemon=True).start()
try:
    t0 = time.monotonic()
    while (S.USE_SIM_TIME and n.now() == 0) and time.monotonic() - t0 < 10:
        time.sleep(0.1)
    ts = n.now()
    ok = PK.Picker(n).place_on_tray()
    print("==== tray placement %s (%.1f s sim) ====" % ("done" if ok else "FAILED", n.now() - ts))
finally:
    ex.shutdown(); n.destroy_node(); rclpy.shutdown()
