#!/usr/bin/env python3
"""
landerpi_mission.py - Sprint 1 demo, LanderPi version (repeatable):
  find the blue cube -> pick it -> put it on the robot's tray -> drive to the OTHER table -> take it from the tray ->
  place it on that table -> back off. Run it again in the same simulation and it carries the cube back.
(The Sprint 1 mission.py for the Jackal/arm robot is a different file and stays as it is.)

Pieces (all in this folder):
  survey_lidar.py  lidar finds tables, arm-mounted camera checks them (base turns only if out of arm reach)
  fast_grab.py     one continuous approach (around the table if needed), obstacle check
  gaze.py          camera model + 4-joint gaze
  pick.py          pick / tray / place through Hiwonder's /kinematics/set_pose_target + /servo_controller
  park_table.py    table fit, odom helpers
Real-robot interfaces only (odom topic for the real robot still to be verified: survey_lidar.ODOM_TOPIC).
Run (WSL, sim):  source ~/hiwonder_msgs_ws/install/setup.bash ; python3 landerpi_mission.py      (real robot: --wall)
"""
import math, sys, threading, time
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
import survey_lidar as S
import park_table as P
import fast_grab as FG
import gaze as G
import pick as PK

PLACE_INSET = 0.03        # m, cube centre this far inside the drop table's edge
BACK_OFF = 0.25           # m, reverse at the end (room + camera view for the next run)
CLEAR_BACK = 0.15         # m, reverse after the pick before turning toward the drop table
PAUSE_TRAY = "--pause-tray" in sys.argv   # debug: stop (robot still) after the tray drop and before the tray pick


def pause(msg):
    if PAUSE_TRAY:
        input("   [PAUSE] %s - run cube_truth.py in the Script Editor, then press Enter " % msg)


class DropTarget:
    """stands in for the gaze tracker at the drop table: a spot PLACE_INSET inside one edge of the table; it is
    recomputed whenever the approach re-fits the table (always the same edge: normal closest to the first choice)"""
    hits = 0

    def __init__(self, centre, tyaw, robot_pos):
        mid, self.na = P.edge_for_cube(centre, tyaw, np.asarray(robot_pos))     # edge facing the robot
        self.cube_o = self.from_table(centre, tyaw)

    def from_table(self, centre, tyaw):
        mid, na = max(P.edges(centre, tyaw), key=lambda e: math.cos(e[1] - self.na))
        self.na = na
        return mid - PLACE_INSET * np.array([math.cos(na), math.sin(na)])

    def tick(self):
        pass


def main():
    rclpy.init()
    n = S.Survey(); ex = SingleThreadedExecutor(); ex.add_node(n)
    odom_hist, joint_hist = [], []

    def on_odom_hist(m):
        q = m.pose.pose.orientation
        odom_hist.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y,
                          math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))
        del odom_hist[:-400]
    n.create_subscription(Odometry, S.ODOM_TOPIC, on_odom_hist, 50)
    n.create_subscription(JointState, "/controller_manager/joint_states", G.joint_history_cb(joint_hist), 50)
    threading.Thread(target=ex.spin, daemon=True).start()
    times = []

    def mark(label, t0):
        times.append((label, n.now() - t0)); return n.now()

    try:
        if not S.wait_ready(n):
            return
        t_start = t = n.now()
        picker = PK.Picker(n)

        # 1. survey
        sv = S.run_survey(n)
        if sv is None or sv["drop"] is None:
            print("ABORT: cube or second table not found"); return
        drop_o = P.to_odom(n, sv["drop"])
        t = mark("survey", t)

        # 2. approach the cube's table + pick
        tracker = G.GazeTracker(n, P.to_odom(n, sv["cube"]), odom_hist, joint_hist, P.to_robot, P.to_odom, S.blue_blob)
        obstacles = FG.Obstacles(n); obstacles.update()
        fit = P.fit_table(n, P.to_odom(n, sv["table"]))
        if fit is None:
            print("ABORT: pick table fit failed"); return
        reason = FG.approach(n, tracker, obstacles, *fit)
        t_meas = n.now()
        while n.now() - t_meas < 1.0:                     # close-range look before the pick
            tracker.tick(); time.sleep(0.02)
        print("-> approach to the cube: %s | %d detections" % (reason, tracker.hits))
        if reason.startswith("EDGE"):
            reason = "REACH"                              # the pick checks the reach itself (IK)
        if reason != "REACH":
            print("ABORT: cube not reached"); return
        t = mark("approach cube", t)
        if not picker.pick(P.to_robot(n, tracker.cube_o)):
            print("ABORT: pick failed"); return
        t = mark("pick", t)

        # 3. onto the tray
        if not picker.place_on_tray():
            print("ABORT: tray placement failed"); return
        t = mark("tray", t)
        pause("cube just placed on the tray")

        # 4. drive to the drop table (back up first: turning next to the table would sweep the corners into it)
        f = np.array([math.cos(n.yaw), math.sin(n.yaw)])
        goal = np.array(n.pos) - CLEAR_BACK * f
        P.drive_to(n, goal[0], goal[1], n.yaw, v_max=0.25, timeout=20.0)
        d = P.to_robot(n, drop_o)
        turn = math.atan2(d[1], d[0])
        if abs(turn) > math.radians(10):                  # face it so the lidar sees it well
            n.turn_base(turn)
        n.wait(0.3); obstacles.update()
        fit = P.fit_table(n, drop_o, radius=0.45)
        if fit is None:
            print("ABORT: drop table not found by the lidar"); return
        centre, tyaw = fit
        target = DropTarget(centre, tyaw, n.pos)
        print("-> drop table: centre odom (%.3f, %.3f), yaw %.0f deg | place spot odom (%.3f, %.3f)" % (
            centre[0], centre[1], math.degrees(tyaw), target.cube_o[0], target.cube_o[1]))
        reason = FG.approach(n, target, obstacles, centre, tyaw)
        spot_o = target.cube_o
        if reason.startswith("EDGE"):
            # stopped at the table edge before the planned spot: put the cube PLACE_INSET past the edge the lidar
            # sees straight ahead (any spot on the table will do), capped at the arm's reach
            spot_R = P.to_robot(n, spot_o)
            pts = np.array([P.to_robot(n, q) for q in obstacles.mem]) if len(obstacles.mem) else np.zeros((0, 2))
            ahead = pts[(pts[:, 0] > P.FRONT) & (np.abs(pts[:, 1] - spot_R[1]) < 0.03)] if len(pts) else pts
            gap = float(ahead[:, 0].min() - P.FRONT) if len(ahead) else obstacles.clearance(0.1, 0.0)   # edge in line with the spot
            x = min(P.FRONT + gap + PLACE_INSET, S.AXIS_X + FG.REACH_MAX)
            spot_o = P.to_odom(n, [x, float(spot_R[1])])
            reason = "REACH"
            print("   stopped at the edge: table %.3f m ahead -> drop spot %.3f m ahead of base_link" % (gap, x))
        print("-> approach to the drop spot: %s | final spot odom (%.3f, %.3f)" % (reason, spot_o[0], spot_o[1]))
        if reason != "REACH":
            print("ABORT: drop spot not reached"); return
        t = mark("drive to drop table", t)

        # 5. tray -> table
        pause("arrived, before the tray pick")
        if not picker.pick_from_tray():
            print("ABORT: tray pick failed"); return
        if not picker.place_at(P.to_robot(n, spot_o)):
            print("ABORT: table placement failed"); return
        t = mark("tray -> table", t)

        # 6. back off
        f = np.array([math.cos(n.yaw), math.sin(n.yaw)])
        goal = np.array(n.pos) - BACK_OFF * f
        P.drive_to(n, goal[0], goal[1], n.yaw, v_max=0.25, timeout=20.0)
        t = mark("back off", t)

        print("\n==== MISSION DONE in %.1f s (sim) ====" % (n.now() - t_start))
        for label, dt in times:
            print("   %-22s %5.1f s" % (label, dt))
    except KeyboardInterrupt:
        pass
    finally:
        n.cmd.publish(Twist())
        ex.shutdown(); n.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
