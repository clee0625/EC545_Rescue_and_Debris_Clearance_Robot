#!/usr/bin/env python3
"""
bench_grasp.py - STATIC grasp bench for the real LanderPi (EC545). ARM ONLY: the wheels are never commanded.

The robot stands still. The user puts ONE object at the pick spot (block centre GRASP_X = 0.165 m ahead of the robot
centre = about 5.6 cm in front of the front bumper, plus --offset cm to the LEFT (+) or RIGHT (-)). Each trial:
  Enter -> arm to boot pose, gripper open -> aimed camera looks (up to 3) -> size + direction (longest view, as v10 r4)
  -> IK grasp (fingertips >= 12 mm above the floor, v10 r5) -> wrist turned (v10 wrist_for_faces) -> down
  -> blocked-arm check (v10 r6) -> contact close + press check (v10 close_to_contact) -> re-grip 90 deg if the first
  touch is wider than WIDE_MM (v10 r4) -> lift --lift m (default 0.05) -> hold --hold s (default 3) -> gripper read
  -> put down + open -> arm up + boot pose -> ONE csv line appended to bench_<tag>_<YYYYmmdd_HHMMSS>.csv

It imports the mission code clear_lane_v10.py (unchanged) from --mission-dir and uses ONLY its non-driving parts
(Mission.look/aim, wrist_for_faces, close_to_contact, read_arm, pick.Picker). Every publish to the wheel topic is
blocked: a zero Twist (the mission's "stop") is dropped, any non-zero Twist raises and ends the run.

Needs, in the robot container (as for the clear_lane missions, real_demo/README.md):
  - the robot driver (bringup) running: /servo_controller, /ros_robot_controller/bus_servo/get_state, camera, TF, odom
  - the IK service, in a second shell:  ros2 launch kinematics kinematics_node.launch.py
  - the EC545 repo copy with simulation/mission/clear_lane_v10.py and real_demo/robot_home/{servo_check.py,
    perception/block_find.py ...} (default /home/ubuntu/ec545/simulation/mission, see --mission-dir)

Run (container):
  python3 -u bench_grasp.py --tag A --offset 0 --trials 10
  python3 -u bench_grasp.py --tag C --offset 3 --look-only     # camera only: no grasp
Ctrl+C at any time: the script stops at once and sends nothing more (the arm stays where it is; use jog.py to go home).
"""
import argparse
import csv
import math
import os
import sys
import threading
import time

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")   # as the missions: BEFORE numpy is imported

TRUE_MM = {"A": (43, 23, 18), "B": (56, 25, 18), "C": (40, 40, 40)}   # L, W, H in mm (user's objects); D: --true-mm
FIELDS = ["time", "tag", "trial", "offset_cm", "true_L_mm", "true_W_mm", "true_H_mm",
          "est_L_mm", "est_W_mm", "est_H_mm", "est_x_m", "est_y_m", "looks_seen", "long_block",
          "heading_deg", "wrist_turn_deg", "wrist_pulse", "regrip",
          "grasp_cmd", "grasp_real", "touch_pulse", "hold_pulse", "readback_close", "readback_after_hold",
          "lag_after_hold", "lift_ok", "outcome", "user_saw", "note"]
OUTCOMES = ("held", "no_touch", "no_press", "pushed_on_top", "wrong_direction", "lost_in_lift", "not_seen", "no_ik", "no_reading")


class NoWheels:
    """stands in for the mission's wheel publisher: zero Twists (the mission's stop) are dropped, anything else raises"""
    def publish(self, t):
        v = (t.linear.x, t.linear.y, t.linear.z, t.angular.x, t.angular.y, t.angular.z)
        if any(abs(x) > 1e-9 for x in v):
            raise RuntimeError("bench_grasp: a NON-ZERO wheel command was attempted and blocked: %s" % (v,))


def main():
    ap = argparse.ArgumentParser(description="EC545 static grasp bench (arm only, wheels never move)")
    ap.add_argument("--tag", required=True, choices=("A", "B", "C", "D"), help="object (A 43x23x18, B 56x25x18, C 40 cube, D any)")
    ap.add_argument("--offset", type=float, default=0.0, help="cm, object centre left (+) / right (-) of straight ahead: 0, 3, -3")
    ap.add_argument("--trials", type=int, default=10)
    ap.add_argument("--true-mm", type=float, nargs=3, default=None, metavar=("L", "W", "H"), help="true size for D (mm)")
    ap.add_argument("--lift", type=float, default=0.05, help="m, lift above the grasp height")
    ap.add_argument("--hold", type=float, default=3.0, help="s, hold in the air before the gripper read")
    ap.add_argument("--looks", type=int, default=3, help="aimed camera looks per trial (the longest view sets the direction)")
    ap.add_argument("--look-only", action="store_true", help="camera looks only, no grasp (arm moves only to aim the camera)")
    ap.add_argument("--mission-dir", default="/home/ubuntu/ec545/simulation/mission", help="folder with clear_lane_v10.py")
    ap.add_argument("--out", default=os.path.dirname(os.path.abspath(__file__)), help="folder for bench_<tag>_<time>.csv")
    a = ap.parse_args()

    sys.path.insert(0, a.mission_dir)
    import clear_lane_v10 as CL          # noqa: E402  (unchanged mission code: its path setup adds perception/ and robot_home/)
    import rclpy                         # noqa: E402
    from rclpy.executors import SingleThreadedExecutor   # noqa: E402

    PK, G, S, BF = CL.PK, CL.G, CL.S, CL.BF
    # real-robot settings exactly as clear_lane_v10.main() --real (v10:2075-2085)
    S.USE_SIM_TIME = False
    CL.REAL = True
    CL.GRIP_OPEN = PK.GRIP_OPEN = CL.REAL_GRIP_OPEN
    PK.GRIP_CLOSE = CL.REAL_GRIP_CLOSE
    G.P_LIM[0] = (G.P_LIM[0][0], min(G.P_LIM[0][1], CL.REAL_J1_MAX))
    BF.SIZE_MAX = max(BF.SIZE_MAX, CL.OBST_SIZE_MAX)

    true = tuple(a.true_mm) if a.true_mm else TRUE_MM.get(a.tag, (None, None, None))
    off_m = a.offset / 100.0
    os.makedirs(a.out, exist_ok=True)
    path = os.path.join(a.out, "bench_%s_%s.csv" % (a.tag, time.strftime("%Y%m%d_%H%M%S")))
    if os.path.exists(path):
        sys.exit("output exists, not overwritten: " + path)

    if CL.SignalHandlerOptions is not None:
        rclpy.init(signal_handler_options=CL.SignalHandlerOptions.NO)
    else:
        rclpy.init()
    n = CL.Mission()
    n.destroy_publisher(n.cmd)                 # the wheel topic is not even advertised by this script
    n.cmd = NoWheels()
    n.help_evt, n.help_busy, n.holding, n.help_t = threading.Event(), False, False, 0.0   # never set: no HELP here
    n.obstacles, n.survey_lane_o, n.goal_minus = [], [], 0
    n.jaw, n.rec = {}, None
    from servo_check import Reader            # noqa: E402  (real_demo/robot_home, on the path via clear_lane_v10)
    n.reader = Reader(rclpy.create_node("bench_grasp_servo_read"), False)   # exits (nothing moved) if the service is missing
    ex = SingleThreadedExecutor(); ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    picker = PK.Picker(n)

    t0 = time.monotonic()
    while n.pos is None or n.yaw is None or n.cinfo is None or not all("joint%d" % i in n.js for i in range(1, 6)):
        if time.monotonic() - t0 > 15.0:
            sys.exit("no odom / camera_info / joint_states after 15 s - is the robot driver running? (nothing was moved)")
        time.sleep(0.1)

    f = open(path, "w", newline="")
    w = csv.DictWriter(f, fieldnames=FIELDS)
    w.writeheader(); f.flush()
    print("bench: tag %s (true L x W x H %s mm), offset %+.1f cm, %d trial(s)%s -> %s" % (
        a.tag, true, a.offset, a.trials, " LOOK ONLY" if a.look_only else "", path))
    print("place the object: centre %.1f cm ahead of the robot centre (= %.1f cm in front of the front bumper), %+.1f cm %s"
          % (100 * CL.GRASP_X, 100 * (CL.GRASP_X - 0.1087), abs(a.offset), "left" if a.offset >= 0 else "right"))
    print("gripper open %d / close limit %.0f | wheels: blocked by this script" % (PK.GRIP_OPEN, CL.CONTACT_LIMIT))

    def read_grip():
        try:
            return n.reader.read(10, tries=2)[0]
        except Exception:  # noqa: BLE001
            return None

    def settled_grip():
        g0 = read_grip()
        for _ in range(CL.SETTLE_TRIES):
            if g0 is None:
                return None
            time.sleep(CL.SETTLE_GAP)
            g1 = read_grip()
            if g1 is None or abs(g1 - g0) <= 2.0:     # 2 pulses = "stopped" (v10:410 SETTLE_TOL for the gripper)
                return g1
            g0 = g1
        return g0

    try:
        for trial in range(1, a.trials + 1):
            row = {k: "" for k in FIELDS}
            row.update(time=time.strftime("%H:%M:%S"), tag=a.tag, trial=trial, offset_cm=a.offset,
                       true_L_mm=true[0], true_W_mm=true[1], true_H_mm=true[2])
            notes = []
            input("\n[trial %d/%d] object in place, hands clear? Enter = the ARM moves (Ctrl+C = stop) " % (trial, a.trials))
            n.boot_pose()

            # ---- looks: aimed at the nominal spot first, then at the last sighting (as v10 live looks) ----
            aim_at = [CL.GRASP_X, off_m, -CL.BASE_UP + 0.015]
            best, seen_n, last = None, 0, None
            for k in range(a.looks):
                if not n.aim(aim_at):
                    notes.append("look %d: no gaze pose" % (k + 1)); continue
                r = n.look()
                cubes = r[1] if r else []
                cand = [c for c in cubes if math.hypot(c["pos"][0] - aim_at[0], c["pos"][1] - aim_at[1]) < CL.LIVE_GATE]
                if not cand:
                    notes.append("look %d: not seen" % (k + 1)); continue
                c = min(cand, key=lambda c: math.hypot(c["pos"][0] - aim_at[0], c["pos"][1] - aim_at[1]))
                seen_n, last = seen_n + 1, c
                aim_at = [c["pos"][0], c["pos"][1], c["pos"][2]]
                if c.get("heading_out_deg") is not None and (best is None or (c.get("length") or 0) > (best.get("length") or 0)):
                    best = c                                   # v10 r4: the LONGEST view decides the direction
            row["looks_seen"] = seen_n
            if last is None:
                row.update(outcome="not_seen", note="; ".join(notes))
                n.boot_pose()
                w.writerow(row); f.flush(); print("->", row["outcome"], row["note"]); continue
            best = best or last
            cube_R, cz = last["pos"][:2], last["pos"][2]
            long_ = bool(best.get("heading_ok"))
            row.update(est_L_mm=round(1000 * (best.get("length") or 0), 1), est_W_mm=round(1000 * (best.get("width") or 0), 1),
                       est_H_mm=round(1000 * (best.get("height") or 0), 1), est_x_m=round(cube_R[0], 4),
                       est_y_m=round(cube_R[1], 4), long_block=int(long_),
                       heading_deg=None if best.get("heading_out_deg") is None else round(best["heading_out_deg"], 1))
            print("   seen %d/%d: %.0f x %.0f x %.0f mm at (%.3f, %+.3f) | %s" % (
                seen_n, a.looks, row["est_L_mm"], row["est_W_mm"], row["est_H_mm"], cube_R[0], cube_R[1],
                "long block" if long_ else "cube-like"))
            if a.look_only:
                row.update(outcome="", note="look only; " + "; ".join(notes))
                n.boot_pose()
                w.writerow(row); f.flush(); continue

            # ---- grasp: v10:1343-1352 (IK + floor clearance) ----
            ax = [cube_R[0] - G.AX, cube_R[1], cz + G.ZOFF]
            gz = max(ax[2] - PK.GRASP_BELOW, -CL.BASE_UP + G.ZOFF + CL.GRASP_TIP_MIN)
            grasp = [ax[0], ax[1], gz]
            p_pre, p_grasp = picker.ik([grasp[0], grasp[1], grasp[2] + PK.PRE_UP]), picker.ik(grasp)
            p_lift = picker.ik([grasp[0], grasp[1], grasp[2] + a.lift])
            if p_pre is None or p_grasp is None:
                row.update(outcome="no_ik", note="; ".join(notes))
                n.boot_pose()
                w.writerow(row); f.flush(); print("-> no IK"); continue
            if p_lift is None:
                notes.append("no IK for +%.0f mm lift: pre pose (+%.0f mm) used" % (1000 * a.lift, 1000 * PK.PRE_UP))
                p_lift = p_pre
            picker.send(p_pre, PK.GRIP_OPEN, PK.T_PRE)
            ww = CL.wrist_for_faces(n, best.get("heading_out_deg"), long_)      # v10:1354-1362
            p_pre, p_grasp, p_lift = list(p_pre), list(p_grasp), list(p_lift)
            if ww is not None:
                p_pre[4] = p_grasp[4] = p_lift[4] = ww[0]
                picker.send(p_pre, None, 0.25 + abs(ww[1]) / 180.0)
                row.update(wrist_turn_deg=round(ww[1], 1), wrist_pulse=int(round(ww[0])))
            else:
                notes.append("wrist not turned (no heading or no TF)")

            has, regrip = None, 0
            for attempt in (1, 2):                                               # v10:1363-1428
                picker.send(p_grasp, None, PK.T_DOWN)
                real = CL.read_arm(n)
                row.update(grasp_cmd=" ".join(str(int(round(v))) for v in p_grasp[:5]),
                           grasp_real=" ".join("?" if v is None else str(int(v)) for v in (real or [])))
                if real is not None and None not in real[1:4] and (
                        real[1] - p_grasp[1] >= CL.BLOCK_D2 or p_grasp[3] - real[3] >= CL.BLOCK_D4):
                    picker.send(p_pre, None, 0.4)
                    notes.append("arm blocked: servo2 %+d servo4 %+d" % (real[1] - p_grasp[1], real[3] - p_grasp[3]))
                    has = "blocked"; break
                has, gp, gt, hold = CL.close_to_contact(n, picker)
                row.update(touch_pulse="" if n.grip_contact is None else int(n.grip_contact),
                           hold_pulse="" if hold is None else int(hold), readback_close="" if gp is None else gp)
                if n.grip_note:
                    notes.append(n.grip_note)
                if not has or not long_ or n.grip_contact is None:
                    break
                wide = 30.0 + (CL.CONTACT_REF - n.grip_contact) / CL.CONTACT_PER_MM
                if wide <= CL.WIDE_MM:
                    break
                if attempt == 2:
                    notes.append("touched %.0f mm wide again after the 90 deg turn" % wide)
                    has = "wrong_direction"; break
                q5 = p_grasp[4] + (375 if p_grasp[4] < 500 else -375)           # 90 deg = 375 pulses (v10:1420)
                notes.append("touched %.0f mm wide: re-grip, wrist %d -> %d" % (wide, p_grasp[4], q5))
                regrip = 1
                picker.send(None, PK.GRIP_OPEN, 0.4)
                picker.send(p_pre, None, 0.4)
                p_pre[4] = p_grasp[4] = p_lift[4] = q5
                picker.send(p_pre, None, 0.8)
            row["regrip"] = regrip

            if has is True:
                picker.send(p_lift, None, PK.T_LIFT)                             # lift
                time.sleep(a.hold)                                               # hold
                g = settled_grip()
                hcmd = n.grip_hold
                row["readback_after_hold"] = "" if g is None else g
                if g is None or hcmd is None:
                    row["outcome"] = "no_reading"
                else:
                    lag = hcmd - g
                    row["lag_after_hold"] = int(lag)
                    row["lift_ok"] = int(lag >= CL.PRESS_LAG)                    # still pressing (v10 r5 rule)
                    row["outcome"] = "held" if lag >= CL.GRIP_HOLD_MIN else "lost_in_lift"
                # put down (v10 r5: released RELEASE_DROP above the grip height), open, up
                p_put = picker.ik([grasp[0], grasp[1], grasp[2] + CL.RELEASE_DROP])
                picker.send(list(p_put[:4]) + [p_grasp[4]] if p_put else p_grasp, None, PK.T_DOWN)
                picker.send(None, PK.GRIP_OPEN, CL.T_RELEASE)
                picker.send(p_pre, None, 0.6)
            else:
                if has is False and n.grip_contact is not None:
                    row["outcome"] = "no_press"                                  # touched, but no press up to CONTACT_LIMIT
                else:
                    row["outcome"] = {"blocked": "pushed_on_top", "wrong_direction": "wrong_direction",
                                      False: "no_touch", None: "no_reading"}[has]
                picker.send(None, PK.GRIP_OPEN, 0.5)
                picker.send(p_pre, None, 0.6)
            n.holding = False
            n.boot_pose()
            u = input("   auto outcome: %s. Enter = agree, or type what you saw (%s / other text): " % (
                row["outcome"], "/".join(OUTCOMES))).strip()
            row["user_saw"] = u or row["outcome"]
            row["note"] = "; ".join(notes)
            w.writerow(row); f.flush()
            print("-> %s | touch %s hold %s read %s after %.0f s | %s" % (
                row["outcome"], row["touch_pulse"], row["hold_pulse"], row["readback_after_hold"], a.hold, row["note"]))
    except KeyboardInterrupt:
        print("\nCtrl+C: stopped. Nothing more is sent; the arm stays where it is (jog.py to go home).")
    finally:
        f.close()
        print("csv:", path)
        try:
            n.destroy_node()
            rclpy.try_shutdown()
        except Exception:  # noqa: BLE001
            pass


if __name__ == "__main__":
    main()
