#!/usr/bin/env python3
"""
carry_test.py - test of CARRYING THE COW OUT, with clear_lane_v12.py r9 (CJ 2026-12-08: "the robot at the cow location
after clearing ... now it's navigation and path clearing while carrying the cow").

Start: robot in the SIDE LANE at its far end, facing the cow (~0.2 m in front); the rest of the arena as it is.
  1. a still look: the side lane (both lines) and the cow
  2. grab (r9: close look, jaws across its body, lift, carry view)
  3. turn 180 deg in place, out of the side lane toward the main lane (the line across ahead = the main lane's far line)
  4. at the main lane: turn 90 deg one way and look for a line across the lane (the finish line - the only one); none
     -> turn the other way
  5. along the main lane until the whole body is past the finish line, the cow put down in front
  Obstacles on the way (r9): round them inside the lane; if impossible: the cow down beside the robot, EVERY object
  blocking the stretch pushed (pick-aside after 2 pushes), the cow grabbed again.
THE WHEELS MOVE (one person at the switch). Frames and a log: runs/carry_test_<time>/.

Run (container, IK running):   python3 carry_test.py --real
Sim (bridge running):           python3 carry_test.py
"""
import argparse, csv, math, os, sys, threading, time


HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import clear_lane_v12 as C          # noqa: E402  (its main() only runs when it is started itself)

PK, G, S, P = C.PK, C.G, C.S, C.P


def main():
    ap = argparse.ArgumentParser(description="carry the cow out of the side lane and past the finish line")
    ap.add_argument("--real", action="store_true", help="real robot")
    ap.add_argument("--yes", action="store_true", help="no Enter prompts between the stages")
    a = ap.parse_args()
    if a.real:
        if input("--real: the WHEELS and the arm move. Robot in the side lane facing the cow, one person at the switch. "
                 "type YES: ").strip() != "YES":
            return
        S.USE_SIM_TIME = False
        C.REAL = True
        C.GRIP_OPEN = PK.GRIP_OPEN = C.REAL_GRIP_OPEN
        PK.GRIP_CLOSE = C.REAL_GRIP_CLOSE
        G.P_LIM[0] = (G.P_LIM[0][0], min(G.P_LIM[0][1], C.REAL_J1_MAX))
    C.rescue_cow_finder()

    if C.SignalHandlerOptions is not None:
        C.rclpy.init(signal_handler_options=C.SignalHandlerOptions.NO)
    else:
        C.rclpy.init()
    n = C.Mission()
    n.help_evt, n.help_busy, n.holding, n.help_t = threading.Event(), True, False, 0.0
    n.obstacles, n.survey_lane_o, n.goal_minus = [], [], 0
    n.rescue_map, n.rescue_placed, n.rescue_on, n.cow_down = [], [], True, False
    n.start_xy = None                                         # no start line in this arena: every cross line counts
    C.BF.SIZE_MAX = max(C.BF.SIZE_MAX, C.OBST_SIZE_MAX)
    n.jaw = {}
    if not a.real:
        n.create_subscription(C.JointState, "joint_states", lambda m: n.jaw.update(zip(m.name, m.position)), 10)
    n.vision = C.Vision(n)
    n.vision.start()
    run_dir = os.path.join(HERE, "runs", time.strftime("carry_test_%Y-%m-%d_%H%M%S"))
    n.rec = C.Recorder(n, run_dir)
    n.rec.start()
    n.reader = None
    if a.real:
        try:
            from servo_check import Reader
            n.reader = Reader(C.rclpy.create_node("carry_test_servo_read"), False)
        except (Exception, SystemExit) as e:  # noqa: BLE001
            print("servo read-back off:", e)
    ex = C.SingleThreadedExecutor(); ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    logf = open(os.path.join(run_dir, os.path.basename(run_dir) + ".csv"), "w", newline="")
    log = csv.writer(logf)
    log.writerow(["t", "state", "odom_x", "odom_y", "odom_yaw_deg", "note"])

    def mark(state, note=""):
        x, y = (n.pos or (float("nan"), float("nan")))
        log.writerow([round(n.now(), 2), state, round(x, 3), round(y, 3), round(math.degrees(n.yaw or 0), 1), note])
        logf.flush()
        print("[%-8s] %s" % (state, note), flush=True)
    n.mark = mark

    def stage(msg):
        if a.yes:
            return True
        return input("%s  [Enter = go on, q = stop] " % msg).strip().lower() != "q"

    picker = PK.Picker(n)
    try:
        t0 = time.monotonic()
        while (n.yaw is None or n.cinfo is None) and time.monotonic() - t0 < 15:
            time.sleep(0.1)
        if n.cinfo is None or n.yaw is None:
            print("no camera_info / odom - camera, base and bridge running?"); return
        # 1. the side lane and the cow
        picker.send(C.BOOT, C.GRIP_OPEN, 1.5)
        r = n.look()
        if n.lane_o is None:                                  # at the far end the lines are mostly BEHIND the camera:
            n.lane_o = (float(n.pos[0]), float(n.pos[1]), float(n.yaw), 0.37)   # the robot's own pose, re-centred by the
            n.lane_fresh = True                                                 # first look that sees the lane (r8 rule)
            mark("TEST", "no lane with both lines in view (the lines are behind the camera here): provisional side lane "
                 "from the robot's pose, 0.37 m wide")
        mark("TEST", "side lane: width %.3f m, heading %+.1f deg from the robot | cow %s" % (
            n.lane_o[3], math.degrees(S.wrap(n.lane_o[2] - n.yaw)),
            "at odom (%.3f, %+.3f)" % tuple(n.cow_o) if getattr(n, "cow_o", None) is not None else "NOT seen in this look"))
        if getattr(n, "cow_o", None) is None:
            for pt in ((0.22, 0.0, -0.03), (0.30, 0.0, -0.03)):
                if C.aim_direct(n, picker, pt):
                    f = n.frame()
                    if f is not None and C.see_cow(n, f[0], f[1], "aimed look", 1.0) is not None:
                        break
        if getattr(n, "cow_o", None) is None:
            mark("TEST", "the cow is not found"); return
        # 2. grab
        if not stage("grab the cow at odom (%.3f, %+.3f)" % tuple(n.cow_o)):
            return
        if not C.rescue_grab(n, picker, mark):
            return
        # 3. turn round, out of the side lane
        if not stage("turn 180 deg and carry it out of the side lane"):
            return
        side = n.lane_o
        n.stop()
        C.drive_to5(n, n.pos[0], n.pos[1], S.wrap(side[2] + math.pi), v_max=C.V_MAX * 0.6, timeout=25.0)
        n.lane_o = (side[0], side[1], S.wrap(side[2] + math.pi), side[3])
        n.lane_fresh = True                                   # the first look that sees the side lane re-centres it
        mark("TEST", "turned 180 deg (heading %.0f deg odom)" % math.degrees(n.yaw))
        n.end_o = None
        a0 = C.lane_coords(n, *n.pos)[0]

        def main_lane_goal():                                 # the side lane ends half a lane width before the line across
            ar = C.lane_coords(n, *n.pos)[0]
            if getattr(n, "end_o", None) is None:
                return C.lane_to_odom(n, min(ar + 0.40, a0 + C.RESCUE_END_MAX), 0.0)
            return C.lane_to_odom(n, C.lane_coords(n, *n.end_o)[0] - n.lane_o[3] / 2, 0.0)
        if not C.rescue_leg(n, picker, mark, main_lane_goal, "at the main lane", carry=True, end=True):
            return
        if getattr(n, "end_o", None) is None:
            mark("TEST", "the main lane's far line was never seen - stopping"); return
        # 4. which way is the finish line?
        side = n.lane_o
        found = None
        for k, sd in enumerate((1.0, -1.0)):
            yaw = S.wrap(side[2] + sd * math.pi / 2)
            n.stop()
            C.drive_to5(n, n.pos[0], n.pos[1], yaw, v_max=C.V_MAX * 0.6, timeout=25.0)
            n.lane_o = (float(n.pos[0]), float(n.pos[1]), yaw, side[3])
            if not C.at_pose(n, n.carry_pose):
                picker.send(n.carry_pose, None, 1.0)
            r = n.look()
            tx = r[0].get("target_x") if r is not None else None
            n.rec.snap("finish_look", getattr(n, "_last_look_raw", None), (n.pos[0], n.pos[1], n.yaw),
                       note="turned %s: line across %s" % ("left" if sd > 0 else "right", "%.2f m ahead" % tx if tx else "NOT seen"))
            mark("TEST", "turned %s at the main lane: line across the lane %s" % (
                "left" if sd > 0 else "right", "%.2f m ahead - the finish line" % tx if tx is not None else "NOT seen"))
            if tx is not None:
                found = tx
                n.end_o = tuple(float(v) for v in P.to_odom(n, (tx, 0.0)))
                break
        if found is None:
            mark("TEST", "no finish line seen either way - stopping"); return
        # 5. past the finish line
        if not stage("carry it past the finish line (%.2f m ahead)" % found):
            return
        a1 = C.lane_coords(n, *n.pos)[0]

        def end_goal():
            ar = C.lane_coords(n, *n.pos)[0]
            if getattr(n, "end_o", None) is None:
                return C.lane_to_odom(n, min(ar + 0.40, a1 + C.RESCUE_END_MAX), 0.0)
            return C.lane_to_odom(n, C.lane_coords(n, *n.end_o)[0] + C.BODY_BACK + 0.03, 0.0)
        if not C.rescue_leg(n, picker, mark, end_goal, "past the finish line", carry=True, end=True):
            return
        C.cow_put_down(n, picker, mark, [(C.GRASP_X, 0.0), (C.GRASP_X + 0.03, 0.0), (C.GRASP_X - 0.02, 0.0)], "past the finish line")
        picker.send(C.BOOT, C.GRIP_OPEN, 1.2)
        mark("TEST", "RESCUED: the cow and the whole body past the finish line")
    except KeyboardInterrupt:
        mark("TEST", "Ctrl+C")
    finally:
        n.stop()
        n.rec.drain()
        logf.close()
        print("frames + log:", run_dir)
        ex.shutdown()
        n.destroy_node()
        C.rclpy.try_shutdown()


if __name__ == "__main__":
    main()
