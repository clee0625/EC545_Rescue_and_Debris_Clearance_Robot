#!/usr/bin/env python3
"""
cow_grab_test.py - quick test of the COW GRAB and PUT-DOWN of clear_lane_v12.py (r8), without the mission
(CJ 2026-12-08: "let's figure out how to grab the cow and putting it down first ... a script to quickly test this").

Put the cow about 0.15-0.25 m in front of the robot (lying or standing, any direction), robot still. The script:
  1. arm home, jaws open; one still look ahead -> find_cow (rescue settings: white share >= --white, top >= --min-top)
  2. close look: camera aimed at the cow -> position, size, direction of its long side   (Enter to go on)
  3. grab: jaws across its body, fingertips --tip-h above the floor, close (real: contact close, hold = first touch
     + --squeeze), lift --pre                                                              (Enter to go on)
  4. (--carry-view) the wrist turned 0 / +-45 / +-90 deg in the home shape (from the other end of the servo range when a
     turn would pass 0 or 1000: 180 deg grips the same way): how much of the image the cow covers, each view saved
  5. hold --hold s, then put it down where it was (fingertips --tip-h + 15 mm), open, lift, home   (Enter to go on)
The WHEELS DO NOT MOVE. If the arm cannot reach the cow, it says so: move the cow and run again.
Every frame is saved as .npz in runs/cow_grab_test_<time>/ (same format as the mission's snapshots).

Run (container, IK running):   python3 cow_grab_test.py --real
Sim (bridge running):           python3 cow_grab_test.py
"""
import argparse, os, sys, threading, time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import clear_lane_v12 as C          # noqa: E402  (its main() only runs when it is started itself)
import cow_find as CFM              # noqa: E402

PK, G, S, P = C.PK, C.G, C.S, C.P


def occluded(f):
    """share of the image the cow covers: depth closer than CARRY_NEAR, or none at all"""
    z = C.depth_m(C.img_to_np(f[1]), f[1].encoding)
    return float(np.mean(~(np.nan_to_num(z, nan=0.0) > C.CARRY_NEAR)))


def carry_view_test(n, picker, q5_grab, base_occ):
    """(2026-12-08 test 2) the home shape with the cow in the jaws, the jaws turned 0 / +-45 / +-90 deg; a turn past the
    servo's 0-1000 range is made from the other end (750 pulses = 180 deg grips the same way, the cow flipped).
    Every view is saved (tag carry_view); the one covering the least is kept."""
    res, seen = [], set()
    for dq in (0, 188, -188, 375, -375):
        q = next((b + dq for b in (q5_grab, q5_grab - 750, q5_grab + 750) if 0 <= b + dq <= 1000), None)
        if q is None or round(q) in seen:
            continue
        seen.add(round(q))
        Pp = list(C.BOOT[:4]) + [q]
        picker.send(Pp, None, max(0.6, max(abs(a - b) for a, b in zip(Pp, n.pulses())) / C.CARRY_SPEED))
        time.sleep(0.3)
        f = n.frame()
        if f is None:
            continue
        tp = C.cam_pose(n, f[1])
        occ = occluded(f)
        n.rec.snap("carry_view", (f[2], f[0], f[1], tp[0] if tp else None, tp[1] if tp else None), n.pose_at(f[2]), color="cow",
                   note="wrist %d (%+.0f deg from the grip): %.0f %% covered / no depth (without the cow %.0f %%)" % (
                       q, 0.24 * dq, 100 * occ, 100 * base_occ))
        held = C.holding(n)[0]
        res.append((occ, dq, q, held))
        print("carry view: wrist %4d (%+4.0f deg): %3.0f %% covered / no depth, %+3.0f %% more than without the cow | %s" % (
            q, 0.24 * dq, 100 * occ, 100 * (occ - base_occ), {True: "held", False: "NOT held", None: "no reading"}[held]))
    if not res:
        return None
    best = min(res, key=lambda t: t[0])
    Pp = list(C.BOOT[:4]) + [best[2]]
    picker.send(Pp, None, max(0.6, max(abs(a - b) for a, b in zip(Pp, n.pulses())) / C.CARRY_SPEED))
    print("carry view kept: wrist %d (%+.0f deg from the grip), %.0f %% covered / no depth" % (best[2], 0.24 * best[1], 100 * best[0]))
    return Pp


def main():
    ap = argparse.ArgumentParser(description="cow grab + put-down test (no wheels)")
    ap.add_argument("--real", action="store_true", help="real robot (real gripper values, servo read-back)")
    ap.add_argument("--tip-h", type=float, default=C.COW_TIP_H, help="fingertips above the floor at the grab, m (default %.3f)" % C.COW_TIP_H)
    ap.add_argument("--pre", type=float, default=C.COW_PRE, help="fingertips this far above the grab height before going down, m")
    ap.add_argument("--squeeze", type=float, default=C.COW_SQUEEZE, help="real: hold = first touch + this many pulses")
    ap.add_argument("--open", type=int, default=None, help="real: gripper open pulse (team rule 200-700; default %d)" % C.REAL_GRIP_OPEN)
    ap.add_argument("--white", type=float, default=0.05, help="cow finder: white share needed (cow_find default 0.15)")
    ap.add_argument("--min-top", type=float, default=0.06, help="cow finder: lowest top accepted, m (cow 69-84 mm, tube 49)")
    ap.add_argument("--hold", type=float, default=3.0, help="seconds held up before the put-down")
    ap.add_argument("--carry-view", action="store_true", help="also try the carry-view wrist angles")
    ap.add_argument("--yes", action="store_true", help="no Enter prompts between the steps")
    a = ap.parse_args()

    if a.real:
        if input("--real: the ARM moves (no wheels). Cow 0.15-0.25 m in front, hands clear. type YES: ").strip() != "YES":
            return
        S.USE_SIM_TIME = False
        C.REAL = True
        op = C.REAL_GRIP_OPEN if a.open is None else max(200, min(700, a.open))
        C.GRIP_OPEN = PK.GRIP_OPEN = op
        PK.GRIP_CLOSE = C.REAL_GRIP_CLOSE
        G.P_LIM[0] = (G.P_LIM[0][0], min(G.P_LIM[0][1], C.REAL_J1_MAX))
    CFM.WHITE_MIN = a.white
    CFM.H_COW = (max(CFM.H_COW[0], a.min_top), CFM.H_COW[1])

    if C.SignalHandlerOptions is not None:
        C.rclpy.init(signal_handler_options=C.SignalHandlerOptions.NO)
    else:
        C.rclpy.init()
    n = C.Mission()
    n.help_evt, n.help_busy, n.holding, n.help_t = threading.Event(), True, False, 0.0
    n.obstacles, n.rescue_map = [], []
    n.jaw = {}
    if not a.real:
        n.create_subscription(C.JointState, "joint_states", lambda m: n.jaw.update(zip(m.name, m.position)), 10)
    n.vision = C.Vision(n)
    n.vision.start()
    run_dir = os.path.join(HERE, "runs", time.strftime("cow_grab_test_%Y-%m-%d_%H%M%S"))
    n.rec = C.Recorder(n, run_dir)
    n.rec.start()
    n.reader = None
    if a.real:
        try:
            from servo_check import Reader
            n.reader = Reader(C.rclpy.create_node("cow_grab_test_servo_read"), False)
        except (Exception, SystemExit) as e:  # noqa: BLE001
            print("servo read-back off:", e)
    ex = C.SingleThreadedExecutor(); ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()

    def mark(state, note=""):
        print("[%-8s] %s" % (state, note), flush=True)
    n.mark = mark

    def step(msg):
        if a.yes:
            return True
        return input("%s  [Enter = go on, q = stop] " % msg).strip().lower() != "q"

    picker = PK.Picker(n)
    try:
        t0 = time.monotonic()
        while (n.yaw is None or n.cinfo is None) and time.monotonic() - t0 < 15:
            time.sleep(0.1)
        if n.cinfo is None:
            print("no camera_info - camera / bridge running?"); return
        print("gripper open %d / close %d | white >= %.2f, top >= %.3f m | fingertips %.3f m up, pre +%.3f m, squeeze %.0f" % (
            C.GRIP_OPEN, PK.GRIP_CLOSE, CFM.WHITE_MIN, CFM.H_COW[0], a.tip_h, a.pre, a.squeeze))
        picker.send(C.BOOT, C.GRIP_OPEN, 1.5)

        # 1. find it (home pose look, then two aimed looks ahead if needed)
        cow, base_occ = None, None
        for k, pt in enumerate([None, (0.22, 0.0, -0.03), (0.30, 0.0, -0.03)]):
            if pt is not None and not C.aim_direct(n, picker, pt):
                continue
            f = n.frame()
            if f is None:
                continue
            if k == 0:
                base_occ = occluded(f)                        # the home view without the cow in the jaws
            tp = C.cam_pose(n, f[1])
            n.rec.snap("find", (f[2], f[0], f[1], tp[0] if tp else None, tp[1] if tp else None), n.pose_at(f[2]), color="cow",
                       note="find look %d" % (k + 1))
            if tp is not None:
                best, note = CFM.find_cow(C.img_to_np(f[0]), C.img_to_np(f[1]), np.array(n.cinfo.k, float).reshape(3, 3),
                                          tp[0], f[1].encoding, T_out_base=tp[1], max_range=1.0)
                print("find look %d: %s | rejected: %s" % (k + 1, "cow at (%.3f, %+.3f), top %.0f mm, white %.2f" % (
                    best["pos"][0], best["pos"][1], 1000 * best["height"], best["white"]) if best else "no cow",
                    "; ".join(note.get("candidates", [])) or "-"))
            cow = C.see_cow(n, f[0], f[1], "find look %d" % (k + 1), 1.0)
            if cow is not None:
                break
        if cow is None:
            print("the cow is not found - see the 'rejected' lines (try --white / --min-top), or move it"); return

        # 2. close look
        if not step("cow found at odom (%.3f, %+.3f): close look" % tuple(n.cow_o)):
            return
        cow = C.cow_close_look(n, picker, mark)
        if cow is None:
            print("close look: not found (frame saved as cow_look)"); return
        c, hd = cow["pos"], cow.get("heading_deg")
        print("close look: cow at (%.3f, %+.3f) from base_link, %.0f x %.0f mm, top %.0f mm, white %.2f, long side %s" % (
            c[0], c[1], 1000 * cow["length"], 1000 * cow["width"], 1000 * cow["height"], cow["white"],
            "?" if hd is None else "%+.0f deg" % hd))

        # 3. grab (no wheels: from where the robot is)
        R = P.to_robot(n, n.cow_o)
        tip = [R[0] - G.AX, R[1], -C.BASE_UP + a.tip_h + G.ZOFF]
        p_pre = C.ik_tip(picker, [tip[0], tip[1], tip[2] + a.pre], PK.PITCH, PK.PITCH_RANGE)
        p_g = C.ik_tip(picker, tip, PK.PITCH, PK.PITCH_RANGE)
        if p_pre is None or p_g is None:
            print("no IK for the grab at (%.3f, %+.3f) from base_link (pre %s, grab %s): move the cow closer to ~(0.17, 0)" % (
                R[0], R[1], p_pre is not None, p_g is not None)); return
        if not step("grab: fingertips %.0f mm up at (%.3f, %+.3f)" % (1000 * a.tip_h, R[0], R[1])):
            return
        picker.send(list(p_pre[:4]) + [n.pulses()[4]], C.GRIP_OPEN, 1.5)
        w = C.wrist_for_faces(n, hd, long_=True) if hd is not None else None
        q5 = w[0] if w is not None else 500
        print("wrist: %s" % (getattr(n, "wrist_dbg", "") if w is not None else "no direction: straight (500)"))
        picker.send(list(p_pre[:4]) + [q5], None, 0.8)
        picker.send(list(p_g[:4]) + [q5], None, PK.T_DOWN + 0.5)
        if a.real and n.reader is not None:
            keep, C.CONTACT_SQUEEZE = C.CONTACT_SQUEEZE, a.squeeze
            try:
                res = C.close_to_contact(n, picker)
            finally:
                C.CONTACT_SQUEEZE = keep
            has, note = res[0], getattr(n, "grip_note", "")
        else:
            picker.send(None, PK.GRIP_CLOSE, PK.T_CLOSE)
            has = C.holding(n)[0]
            note = getattr(n, "sim_grip_note", "")
        print("close: %s | %s" % ({True: "HELD", False: "NOT held", None: "no reading"}[has], note))
        n.holding = has is not False
        picker.send(list(p_pre[:4]) + [q5], None, 1.0)
        has2 = C.holding(n)
        print("after the lift: %s (real pulse %s)" % ({True: "still held", False: "NOT held", None: "no reading"}[has2[0]], has2[1]))

        # 4. carry view
        if a.carry_view and n.holding:
            carry_view_test(n, picker, q5, base_occ if base_occ is not None else 0.0)
        time.sleep(max(0.0, a.hold))
        has3 = C.holding(n)
        print("after %.1f s: %s (real pulse %s)" % (a.hold, {True: "still held", False: "NOT held", None: "no reading"}[has3[0]], has3[1]))

        # 5. put down where it was
        if not step("put the cow down at (%.3f, %+.3f)" % (R[0], R[1])):
            return
        keep_h, C.COW_TIP_H = C.COW_TIP_H, a.tip_h
        try:
            C.cow_put_down(n, picker, mark, [(R[0], R[1]), (R[0] - 0.02, R[1]), (R[0] + 0.02, R[1])], "where it was")
        finally:
            C.COW_TIP_H = keep_h
        picker.send(C.BOOT, C.GRIP_OPEN, 1.5)
        print("done - frames in", run_dir)
    except KeyboardInterrupt:
        print("Ctrl+C")
    finally:
        n.stop()
        n.rec.drain()
        ex.shutdown()
        n.destroy_node()
        C.rclpy.try_shutdown()


if __name__ == "__main__":
    main()
