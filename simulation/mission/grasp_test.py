#!/usr/bin/env python3
"""grasp_test.py - grasp ONLY, no wheels (EC545, CJ 2026-12-05). Separates "the camera put the block in the wrong place"
from "the arm did not get to where it was sent". Same perception and grip code as clear_lane_v10.py r6 (imported).

One trial per run:
  1. arm home, one look -> the block nearest the pick spot (GRASP_X = 16.5 cm ahead of base_link
     = about 5.6 cm in front of the robot's front edge)
  2. up to 3 aimed looks (as v10's live looks): position, size, direction of each are printed
  3. you measure the block with a ruler and type it in (Enter = skip)
  4. --grab: v10's grab (IK, wrist, down, blocked check, contact close, width retry), lift, hold 2 s,
     you say whether it held, block put back down, jaws open, arm home
  5. one row per trial in grasp_tests.csv (next to this file)
The wheels are never commanded (the looks send zero speed only, as in v10).

Place the block about 5.6 cm in front of the robot's front edge, centred (then 3 cm and 6 cm to one side).
Objects: the baseline's 30 mm kit cube (control: if it fails too, the cause is the code, not the object),
a long dark wood block, the light wood cube; the black stopper once.

Run in the container (kinematics service running; the robot's front edge as the ruler's zero):
    python3 grasp_test.py --real --label kitcube_0cm --grab
    python3 grasp_test.py --real --label wood_long_3cm_left --grab
"""
import argparse, csv, math, os, threading, time

import rclpy
from rclpy.executors import SingleThreadedExecutor

import clear_lane_v10 as M
from clear_lane_v10 import G, P, PK, S

HERE = os.path.dirname(os.path.abspath(__file__))
AIMED_LOOKS = 3
PICK_GATE = 0.15      # m: the block nearest the pick spot within this is the test block
HOLD_S = 2.0          # s held up before asking whether it held


def ask(q):
    try:
        return input(q).strip()
    except EOFError:
        return ""


def num(s):
    try:
        return float(s)
    except ValueError:
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--real", action="store_true", help="real robot (required)")
    ap.add_argument("--label", required=True, help="object + placement, e.g. wood_long_3cm_left")
    ap.add_argument("--grab", action="store_true", help="also grab, lift, put back (else looks only)")
    a = ap.parse_args()
    if not a.real:
        raise SystemExit("real robot only: add --real")
    print("--real: the ARM moves (no wheels). Hand on the switch.")
    if ask("type YES to continue: ") != "YES":
        return
    S.USE_SIM_TIME = False                                    # as v10 main() with --real
    M.REAL = True
    M.GRIP_OPEN = PK.GRIP_OPEN = M.REAL_GRIP_OPEN
    PK.GRIP_CLOSE = M.REAL_GRIP_CLOSE
    G.P_LIM[0] = (G.P_LIM[0][0], min(G.P_LIM[0][1], M.REAL_J1_MAX))
    M.BF.SIZE_MAX = max(M.BF.SIZE_MAX, M.OBST_SIZE_MAX)
    if M.SignalHandlerOptions is not None:                   # as v10: Ctrl+C -> KeyboardInterrupt, ROS stays up
        rclpy.init(signal_handler_options=M.SignalHandlerOptions.NO)
    else:
        rclpy.init()
    n = M.Mission()
    n.help_evt, n.help_busy, n.holding, n.help_t = threading.Event(), False, False, 0.0
    n.obstacles, n.rec, n.jaw = None, None, {}
    from servo_check import Reader
    n.reader = Reader(rclpy.create_node("grasp_test_servo_read"), False)
    ex = SingleThreadedExecutor()
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    row = {"time": time.strftime("%H:%M:%S"), "label": a.label}

    def mark(state, note=""):
        print("[%-6s] %s" % (state, note), flush=True)

    t0 = time.monotonic()
    while (n.yaw is None or n.cinfo is None) and time.monotonic() - t0 < 15:
        time.sleep(0.1)
    if n.yaw is None or n.cinfo is None:
        raise SystemExit("no odom / camera_info - robot board and camera up?")
    picker = PK.Picker(n)
    p_pre = None
    try:
        print("block about %.1f cm in front of the front edge (base_link x %.3f), centred or to one side" % (
            100 * (M.GRASP_X - P.FRONT), M.GRASP_X))
        n.boot_pose()
        r = n.look()
        if r is None:
            raise SystemExit("no frame / TF from the home pose")
        want = (M.GRASP_X, 0.0)
        c = M.match_gate(r[1], "block", want, PICK_GATE)
        mark("LOOK", "home look: %d block(s): %s" % (len(r[1]), ", ".join(
            "(%.3f, %+.3f) %.0fx%.0f mm" % (b["pos"][0], b["pos"][1], 1000 * b["length"], 1000 * b["width"]) for b in r[1]) or "-"))
        if c is None:
            raise SystemExit("no block within %.0f cm of the pick spot (%.3f, 0) base_link = ~%.1f cm in front of the front edge" % (
                100 * PICK_GATE, M.GRASP_X, 100 * (M.GRASP_X - P.FRONT)))
        cube_R, cz = list(c["pos"][:2]), c["pos"][2]
        best = None                                           # (length, look no., heading, heading_ok) - v10 r4: longest view
        for k in range(AIMED_LOOKS):
            if not n.aim((cube_R[0], cube_R[1], cz)):
                mark("LOOK", "aimed look %d: no gaze pose" % (k + 1)); break
            r2 = n.look()
            s = M.match_gate(r2[1], "block", cube_R, M.LIVE_GATE) if r2 else None
            if s is None:
                mark("LOOK", "aimed look %d: block NOT seen" % (k + 1)); continue
            cube_R, cz = list(s["pos"][:2]), s["pos"][2]
            mark("LOOK", "aimed look %d: centre (%.3f, %+.3f, z %.3f) base_link = %.1f cm in front of the front edge, %+.1f cm left "
                 "| %.0f x %.0f mm, top %.0f mm | long side %s deg (%s)" % (
                     k + 1, cube_R[0], cube_R[1], cz, 100 * (cube_R[0] - P.FRONT), 100 * cube_R[1], 1000 * s["length"],
                     1000 * s["width"], 1000 * (s.get("height") or 0), "?" if s.get("heading_out_deg") is None else
                     "%.0f" % s["heading_out_deg"], "sure" if s.get("heading_ok") else "unsure"))
            if s.get("heading_out_deg") is not None and (best is None or (s.get("length") or 0) > best[0]):
                best = ((s.get("length") or 0.0), k + 1, s["heading_out_deg"], bool(s.get("heading_ok")), s.get("width") or 0.0)
        row.update(cam_front_cm=round(100 * (cube_R[0] - P.FRONT), 1), cam_left_cm=round(100 * cube_R[1], 1),
                   cam_z=round(cz, 3), cam_len_mm=round(1000 * best[0]) if best else "", cam_wid_mm=round(1000 * best[4]) if best else "",
                   cam_heading_deg=round(best[2]) if best else "", cam_long=best[3] if best else "")
        print("\nRULER (Enter = skip). Zero = the robot's front edge, centreline = the middle of the robot.")
        row["ruler_front_cm"] = num(ask("  block centre, cm in front of the front edge: "))
        row["ruler_left_cm"] = num(ask("  block centre, cm LEFT of the centreline (right = minus): "))
        row["ruler_long_side"] = ask("  long side points: a = straight ahead, c = across, d = diagonal, s = square: ")
        if row["ruler_front_cm"] is not None and row["ruler_left_cm"] is not None:
            mark("ERROR", "camera - ruler: %+.1f cm forward, %+.1f cm left" % (
                row["cam_front_cm"] - row["ruler_front_cm"], row["cam_left_cm"] - row["ruler_left_cm"]))
        if not a.grab:
            return
        if ask("grab now? (y/n): ").lower() != "y":
            return
        # ---- v10 r6 grab, straight from track_pick (no wheels, no recorder) ----
        ax = [cube_R[0] - G.AX, cube_R[1], cz + G.ZOFF]
        grasp = [ax[0], ax[1], max(ax[2] - PK.GRASP_BELOW, -M.BASE_UP + G.ZOFF + M.GRASP_TIP_MIN)]
        n.grasp_tip_z = grasp[2] - G.ZOFF
        p_pre, p_grasp = picker.ik([grasp[0], grasp[1], grasp[2] + PK.PRE_UP]), picker.ik(grasp)
        if p_pre is None or p_grasp is None:
            row["result"] = "no IK"; mark("PICK", "no IK for (%.3f, %+.3f)" % tuple(cube_R)); return
        picker.send(p_pre, PK.GRIP_OPEN, PK.T_PRE)
        w = M.wrist_for_faces(n, best[2] if best else None, best[3] if best else False)
        if w is not None:
            p_pre, p_grasp = list(p_pre), list(p_grasp)
            p_pre[4] = p_grasp[4] = w[0]
            picker.send(p_pre, None, 0.25 + abs(w[1]) / 180.0)
            mark("PICK", "wrist turned %+.0f deg (servo 5 -> %.0f) | %s" % (w[1], w[0], getattr(n, "wrist_dbg", "")))
        row["wrist_turn_deg"] = round(w[1]) if w else ""
        has = None
        for attempt in (1, 2):
            picker.send(p_grasp, None, PK.T_DOWN)
            real = M.read_arm(n)
            if real is not None:
                dif = [None if v is None else int(v - c_) for v, c_ in zip(real, p_grasp[:5])]
                mark("PICK", "grasp pose commanded %s | real %s | real - commanded %s" % (
                    [int(round(v)) for v in p_grasp[:5]], real, dif))
                row["servo2_off"], row["servo4_off"] = dif[1], dif[3]
            if real is not None and None not in real[1:4] and (
                    real[1] - p_grasp[1] >= M.BLOCK_D2 or p_grasp[3] - real[3] >= M.BLOCK_D4):
                picker.send(p_pre, None, 0.4)
                row["result"] = "blocked"
                mark("PICK", "arm BLOCKED on the way down: lifted without closing"); return
            n.holding = True
            has, gp, gt, hold = M.close_to_contact(n, picker)
            mark("PICK", "contact close: %s | real %s | hold %s | %s C | %s" % (has, gp, hold, gt, n.grip_note))
            row.update(contact=n.grip_contact, hold=hold, grip_real=gp)
            wide = None
            if has and best and best[3] and n.grip_contact is not None:
                wide = 30.0 + (M.CONTACT_REF - n.grip_contact) / M.CONTACT_PER_MM
            if wide is None or wide <= M.WIDE_MM:
                break
            if attempt == 2:
                has = False; mark("PICK", "touched %.0f mm wide again after the 90 deg turn" % wide); break
            q5 = p_grasp[4] + (375 if p_grasp[4] < 500 else -375)
            mark("PICK", "touched %.0f mm wide: along the LONG side - open, lift, wrist 90 deg (servo 5 %d -> %d), again" % (
                wide, p_grasp[4], q5))
            picker.send(None, PK.GRIP_OPEN, 0.4)
            picker.send(p_pre, None, 0.4)
            p_pre, p_grasp = list(p_pre), list(p_grasp)
            p_pre[4] = p_grasp[4] = q5
            picker.send(p_pre, None, 0.8)
        if not has:
            row["result"] = "no grip"
            picker.send(None, PK.GRIP_OPEN, PK.T_CLOSE); picker.send(p_pre, None, 0.6); return
        picker.send(p_pre, None, PK.T_LIFT)
        time.sleep(HOLD_S)
        h2, gp2, _ = M.holding(n)
        mark("HOLD", "after %.0f s up: gripper real %s (hold %s)" % (HOLD_S, gp2, n.grip_hold))
        row["held_cj"] = ask("did it hold the block up? (y/n): ").lower()
        row["result"] = "held" if row["held_cj"] == "y" else "dropped"
        put = picker.ik([grasp[0], grasp[1], n.grasp_tip_z + G.ZOFF + M.RELEASE_DROP])
        if put is not None:
            put = list(put); put[4] = p_grasp[4]
            picker.send(put, None, PK.T_DOWN)
        picker.send(None, PK.GRIP_OPEN, PK.T_CLOSE)
        n.holding = False
    except KeyboardInterrupt:
        print("\nCtrl+C: jaws open, arm up and home")
        row.setdefault("result", "stopped by hand")
        picker.send(None, PK.GRIP_OPEN, 0.5)
    finally:
        if p_pre is not None:
            picker.send(p_pre, None, 0.6)
        n.boot_pose()
        path = os.path.join(HERE, "grasp_tests.csv")
        new = not os.path.exists(path)
        cols = ["time", "label", "cam_front_cm", "cam_left_cm", "cam_z", "cam_len_mm", "cam_wid_mm", "cam_heading_deg", "cam_long",
                "ruler_front_cm", "ruler_left_cm", "ruler_long_side", "wrist_turn_deg", "servo2_off", "servo4_off", "contact",
                "hold", "grip_real", "held_cj", "result"]
        with open(path, "a", newline="") as f:
            w_ = csv.DictWriter(f, cols, extrasaction="ignore")
            if new:
                w_.writeheader()
            w_.writerow(row)
        print("row written to", path)
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
