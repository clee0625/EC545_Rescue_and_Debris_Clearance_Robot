#!/usr/bin/env python3
"""test_queue_retry.py (SY, TASK_231 STEP 3) - offline test of the object memory / retry-once / camera-first code of
clear_lane_v10_sy3.py. Python only (no ROS, no robot).

The REAL functions are cut out of the file with ast (mem_*, sy_*, fail_kind, retry_dz, retry_q5, lane helpers, match_gate,
detour_goal, _seg_hits_box) together with its literal top-level constants. Stubs replace the robot:
  * a flat world: lane = odom x axis (along = x, across = y), lane width 0.37 m;
  * n.look(): every object of the world 0.10 .. 1.5 m ahead within +-45 deg -> a detection (no noise, no occlusion);
  * n.aim(): always True; drive(): the robot jumps to the (lane-clamped, real clamp()) goal;
  * handle_cube(): scripted (success = object removed + robot at the pick spot; failure = n.sy_fail set).
The main loop is NOT run: driver() below repeats its SY memory branch (LOOK -> mem_feed -> DONE check -> mem_next ->
sy_visit or a step ahead) with the real functions.
Usage: python3 test_queue_retry.py [clear_lane_v10_sy3.py]
"""
import ast
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
FUNCS = ("lane_coords", "lane_to_odom", "lane_limit", "clamp", "gap", "match_gate", "_seg_hits_box", "detour_goal",
         "mem_list", "mem_lane", "mem_open", "mem_count", "mem_log", "mem_add", "mem_half_fov", "mem_feed", "mem_unskipped",
         "mem_next", "mem_dedupe", "fail_kind", "retry_dz", "retry_q5", "mem_fail", "sy_relocate", "sy_back", "sy_visit",
         "sy_handle", "mem_report")


def load(path):
    src = open(path).read()
    tree = ast.parse(src)
    ns = {"math": math}
    for node in tree.body:
        if isinstance(node, ast.Assign) and all(isinstance(t, (ast.Name, ast.Tuple)) for t in node.targets):
            try:
                ast.literal_eval(node.value)
            except ValueError:
                continue
            exec(compile(ast.Module([node], []), path, "exec"), ns)
    got = set()
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and node.name in FUNCS:
            exec(compile(ast.Module([node], []), path, "exec"), ns)
            got.add(node.name)
    miss = set(FUNCS) - got
    if miss:
        sys.exit("missing in %s: %s" % (path, sorted(miss)))
    return ns


class Obj:
    pass


class World:
    def __init__(self, ns, objs, robot_x=0.0, robot_y=0.0):
        self.ns, self.objs, self.ev, self.log, self.calls = ns, [dict(o=o, on=True) for o in objs], [], [], []
        n = Obj()
        n.pos, n.yaw, n.lane_o = (robot_x, robot_y), 0.0, (0.0, 0.0, 0.0, 0.37)
        n.cinfo = Obj()
        n.cinfo.width, n.cinfo.k = 640, [320.0, 0, 320, 0, 320.0, 240, 0, 0, 1]   # half fov 45 deg
        n.mem, n.obstacles = None, []
        n.stop = lambda: self.ev.append(("stop",))
        n.aim = lambda p: (self.ev.append(("aim", round(p[0], 3), round(p[1], 3))), True)[1]
        n.look = self.look
        n.mark = self.mark
        self.n = n
        P = Obj()
        P.FRONT = 0.1087
        P.to_robot = lambda n_, o: (o[0] - n_.pos[0], o[1] - n_.pos[1])          # yaw 0
        P.to_odom = lambda n_, r: (r[0] + n_.pos[0], r[1] + n_.pos[1])
        ns.update(P=P, drive=self.drive, handle_cube=self.handle_cube, on_obstacle=lambda n_, o: None,
                  to_odom_at=lambda pose, r: (r[0] + pose[0], r[1] + pose[1]), SY_MEM=True)
        self.script = []                                     # outcomes of handle_cube, in order

    def mark(self, st, msg):
        self.log.append("[%s] %s" % (st, msg))

    def look(self):
        c = []
        for ob in self.objs:
            if not ob["on"]:
                continue
            x, y = ob["o"][0] - self.n.pos[0], ob["o"][1] - self.n.pos[1]
            if 0.10 <= x <= 1.5 and abs(math.atan2(y, x)) < math.radians(45):
                c.append(dict(color="block", pos=(x, y, -0.04), length=0.03, width=0.03))
        self.ev.append(("look", len(c)))
        return ({"lane_ok": True}, c, None)

    def drive(self, n, gx, gy, gyaw, max_step=None, slow=False):
        gx, gy, _, _ = self.ns["clamp"](n, gx, gy, gyaw)
        dx, dy = gx - n.pos[0], gy - n.pos[1]
        d = math.hypot(dx, dy)
        if max_step is not None and d > max_step:
            gx, gy = n.pos[0] + dx * max_step / d, n.pos[1] + dy * max_step / d
        self.ev.append(("drive", round(gx, 3), round(gy, 3)))
        n.pos = (gx, gy)
        return math.hypot(gx - n.pos[0], gy - n.pos[1]), False

    def nearest(self, o):
        best = None
        for ob in self.objs:
            d = math.hypot(ob["o"][0] - o[0], ob["o"][1] - o[1])
            if ob["on"] and d < 0.05 and (best is None or d < best[0]):
                best = (d, ob)
        return best[1] if best else None

    def handle_cube(self, n, picker, color, cube_o, cz, placed_o, mark):
        out = self.script.pop(0) if self.script else "ok"
        self.calls.append(dict(o=(round(cube_o[0], 3), round(cube_o[1], 3)), retry=getattr(n, "sy_retry", None),
                               q5=getattr(n, "sy_q5", None), out=out))
        self.ev.append(("handle", round(cube_o[0], 3), round(cube_o[1], 3)))
        ob = self.nearest(cube_o)
        n.pos = (cube_o[0] - 0.165, n.pos[1])                # base at the pick spot
        if out == "ok":
            if ob:
                ob["on"] = False
            n.sy_q5_used = 480.0
            return True
        if out == "lost_carry":                               # carried with the gripper NOT pressing; it fell at the spot
            n.sy_carry_np, n.sy_q5_used = True, 480.0
            return True
        if out == "push":                                     # no touch, the block slid 25 mm sideways
            n.sy_fail, n.sy_q5_used = "no touch", 480.0
            if ob:
                ob["o"] = (ob["o"][0], ob["o"][1] + 0.025)
            return "lost"
        if out == "vanish":                                   # no touch and the block is no longer there
            n.sy_fail, n.sy_q5_used = "no touch", 480.0
            if ob:
                ob["on"] = False
            return "lost"
        n.sy_fail, n.sy_q5_used = out, 480.0                  # "no touch" / "no press" / "BLOCKED on the way down"
        return "lost"


def driver(w, max_steps=40):
    """the SY memory branch of the main loop, with the real functions; returns (targets in order, DONE reached at step)"""
    ns, n = w.ns, w.n
    cleared = 0
    for step in range(max_steps):
        r = n.look()
        ns["mem_feed"](n, r[1], w.mark)
        if not ns["mem_open"](n):
            w.mark("DONE", "%d cleared, nothing open" % cleared)
            return cleared, step
        e = ns["mem_next"](n)
        if e["status"] == "retry1" or ns["P"].to_robot(n, e["o"])[0] <= 0.68:
            hc = ns["sy_visit"](n, None, e, [], w.mark)
            if hc is True:
                cleared += 1
        else:
            ae, _ = ns["mem_lane"](n, e)
            gx, gy = ns["lane_to_odom"](n, ae - ns["MEM_BACK_X"], 0.0)
            w.drive(n, gx, gy, 0.0, max_step=0.15)
    return cleared, None


def t1(path):
    ns = load(path)
    w = World(ns, [(0.6, 0.0), (0.4, 0.0), (0.5, 0.0)])
    cl, done = driver(w)
    order = [c["o"][0] for c in w.calls]
    ok = order == [0.4, 0.5, 0.6] and cl == 3 and done is not None and all(e["status"] == "done" for e in w.n.mem)
    # DONE only after the third pick: the DONE line is the last line, after 3 handle calls
    ok = ok and w.log[-1].startswith("[DONE]") and sum(1 for x in w.ev if x[0] == "handle") == 3
    return ok, "targets %s, cleared %d, DONE at loop step %s, statuses %s" % (order, cl, done, [e["status"] for e in w.n.mem])


def t2(path):
    ns = load(path)
    w = World(ns, [(0.5, 0.0)], robot_x=0.9)
    ns["mem_add"](w.n, (0.5, 0.0), "block", -0.04, 0.03, "survey")      # remembered (survey), now behind the robot
    cl, done = driver(w)
    drv = [x for x in w.ev if x[0] == "drive"]
    ok = cl == 1 and w.calls and abs(w.calls[0]["o"][0] - 0.5) < 1e-6 and drv and abs(drv[0][1] - 0.1) < 1e-6 and drv[0][2] == 0.0
    i_d = w.ev.index(drv[0]) if drv else -1
    i_l = next((i for i, x in enumerate(w.ev) if x[0] == "look" and i > i_d and x[1] > 0), None)
    i_h = next((i for i, x in enumerate(w.ev) if x[0] == "handle"), None)
    ok = ok and i_l is not None and i_h is not None and i_d < i_l < i_h
    return ok, "robot at along 0.90, object at 0.50 behind: drove back to %s (along, across), looked, picked at %s, cleared %d" % (
        drv[0][1:] if drv else None, w.calls[0]["o"] if w.calls else None, cl)


def t3(path):
    res = []
    for d, want in ((0.020, 1), (0.040, 2)):
        for axis in ("along", "across"):
            ns = load(path)
            w = World(ns, [])
            dx, dy = (d, 0.0) if axis == "along" else (0.0, d)
            c = [dict(color="block", pos=(0.50, 0.0, -0.04), length=0.03, width=0.03),
                 dict(color="block", pos=(0.50 + dx, dy, -0.04), length=0.03, width=0.03)]
            ns["mem_feed"](w.n, c, w.mark)
            res.append((d, axis, len(w.n.mem), want))
    ok = all(r[2] == r[3] for r in res)
    return ok, "; ".join("%.0f mm %s -> %d object(s) (want %d)" % (1000 * a, b, c, d) for a, b, c, d in res)


def t4_one(path, kind_out, want_kind, want_reason):
    ns = load(path)
    w = World(ns, [(0.4, 0.0)])
    w.script = [kind_out, kind_out]
    driver(w)
    e = w.n.mem[0]
    q5 = ns["retry_q5"](want_kind, 480.0, w.calls[1]["q5"]) if len(w.calls) > 1 else None
    dz = ns["retry_dz"](want_kind)
    want_q5, want_dz = (855.0, 0.003) if want_kind == "blocked" else (480.0, 0.0)
    sk = [x for x in w.log if "SKIPPED object at (0.40, +0.00) after 1 retry: " + want_reason in x]
    ok = (len(w.calls) == 2 and w.calls[0]["retry"] is None and w.calls[1]["retry"] == want_kind and e["tries"] == 1
          and e["status"] == "skipped" and q5 == want_q5 and abs(dz - want_dz) < 1e-9 and len(sk) == 1)
    return ok, "%s: picks %d, retry kind on the 2nd = %s, retry wrist %s (want %s), fingertips +%.0f mm, tries %d, status %s, " \
               "log '%s'" % (want_kind, len(w.calls), w.calls[1]["retry"] if len(w.calls) > 1 else None, q5, want_q5,
                             1000 * dz, e["tries"], e["status"], sk[0].split("] ", 1)[1] if sk else "MISSING")


def t4(path):
    rs = [t4_one(path, "no touch", "no_touch", "no touch"),
          t4_one(path, "BLOCKED on the way down", "blocked", "BLOCKED on the way down"),
          t4_one(path, "no press", "no_press", "no press"),
          t4_one(path, "lost_carry", "lost_carry", "lost in carry")]
    return all(r[0] for r in rs), "\n      ".join(r[1] for r in rs)


def t5(path):
    ns = load(path)
    w = World(ns, [(0.4, 0.0)])
    w.script = ["push", "ok"]                               # no touch, the block slid +25 mm; the retry succeeds
    cl, _ = driver(w)
    h = [i for i, x in enumerate(w.ev) if x[0] == "handle"]
    between = w.ev[h[0] + 1:h[1]] if len(h) == 2 else []
    looked = [x for x in between if x[0] == "look" and x[1] > 0]
    aimed = [x for x in between if x[0] == "aim"]
    moved = len(w.calls) == 2 and abs(w.calls[1]["o"][1] - 0.025) < 1e-6
    ok = len(h) == 2 and looked and aimed and moved and cl == 1
    return ok, "events between the failed pick and the retry: %s | retry grasped at %s (block moved to y +0.025) | cleared %d" % (
        [x[0] for x in between], w.calls[1]["o"] if len(w.calls) > 1 else None, cl)


def t6(path):
    ns = load(path)
    w = World(ns, [(0.4, 0.0)])
    w.script = ["vanish"]
    driver(w)
    e = w.n.mem[0]
    h = [i for i, x in enumerate(w.ev) if x[0] == "handle"]
    looks = [x for x in w.ev[h[0] + 1:] if x[0] == "look"] if h else []
    sk = [x for x in w.log if "SKIPPED object at (0.40, +0.00) after 1 retry: not found" in x]
    ok1 = len(h) == 1 and e["status"] == "skipped" and e["reason"] == "not found" and len(sk) == 1
    # a remembered (survey) object that is not there at all: skipped (not found), no pick
    ns2 = load(path)
    w2 = World(ns2, [], robot_x=0.0)
    ns2["mem_add"](w2.n, (0.9, 0.0), "block", -0.04, 0.03, "survey")
    w2.n.pos = (0.95, 0.0)                                 # the robot is beside it: no gone check possible, visit it
    driver(w2)
    e2 = w2.n.mem[0]
    sk2 = [x for x in w2.log if "SKIPPED object at (0.90, +0.00) (not found)" in x]
    ok2 = not w2.calls and e2["status"] == "skipped" and len(sk2) == 1
    return ok1 and ok2, "failed then gone: picks %d, looks after the failure %d (first = the driver's LOOK), status %s '%s' | " \
                        "remembered but absent: picks %d, status %s, log '%s'" % (
                            len(h), len(looks), e["status"], e["reason"], len(w2.calls), e2["status"],
                            sk2[0].split("] ", 1)[1] if sk2 else "MISSING")


def t7(path):
    """extra: gone check and the 'behind another object stays pending' rule"""
    ns = load(path)
    w = World(ns, [])
    ns["mem_add"](w.n, (0.40, 0.00), "block", -0.04, 0.03, "survey")        # in view, will not be seen -> gone
    ns["mem_add"](w.n, (0.55, 0.10), "block", -0.04, 0.03, "survey")        # behind a detection at (0.33, 0.06) -> pending
    c = [dict(color="block", pos=(0.33, 0.06, -0.04), length=0.03, width=0.03)]
    ns["mem_feed"](w.n, c, w.mark)
    st = [e["status"] for e in w.n.mem]
    return st[:2] == ["gone", "pending"], "statuses %s (want gone, pending, + the new detection pending)" % st


def t8(path):
    """extra: the detour guard (D)"""
    ns = load(path)
    w = World(ns, [])
    w.n.obstacles = [dict(p1=(0.70, -0.13), p2=(0.70, -0.01), L=0.121, r=0.0165, why="121 x 33 mm")]
    wx, wy, det = ns["detour_goal"](w.n, 1.2, 0.0)
    ref = [x for x in w.log if "DETOUR refused: body would leave the lane" in x]
    return det is not None and det[0] == 0.0 and (wx, wy) == w.n.pos and len(ref) == 1, \
        "obstacle 121 x 33 mm across the lane at 0.70: det side %s, goal = robot position %s, log '%s'" % (
            det[0] if det else None, (wx, wy) == w.n.pos, ref[0].split("] ", 1)[1][:110] if ref else "MISSING")


def t9(path):
    """extra: a skipped object is never a target again (its detection is filtered out)"""
    ns = load(path)
    w = World(ns, [])
    e = ns["mem_add"](w.n, (0.40, 0.0), "block", -0.04, 0.03, "look")
    e["status"] = "skipped"
    c = [dict(color="block", pos=(0.43, 0.02, -0.04)), dict(color="block", pos=(0.60, 0.0, -0.04))]
    keep = ns["mem_unskipped"](w.n, c)
    return len(keep) == 1 and keep[0]["pos"][0] == 0.60, "detections 0.43 (36 mm from the skipped one) and 0.60 -> kept %s" % (
        [k["pos"][0] for k in keep])


TESTS = [("1 three objects on one line 0.4/0.5/0.6", t1), ("2 pending object behind the robot", t2),
         ("3 merge 20 mm / 40 mm", t3), ("4 one retry per failure type, then skipped", t4),
         ("5 camera look before the retry grasp", t5), ("6 not found -> skipped (not found)", t6),
         ("7 extra: gone / hidden stays pending", t7), ("8 extra: detour refused", t8), ("9 extra: skipped not re-targeted", t9)]


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "clear_lane_v10_sy3.py")
    print("file:", os.path.basename(path))
    allok = True
    print("| test | result | detail |")
    print("|---|---|---|")
    for name, f in TESTS:
        try:
            ok, msg = f(path)
        except Exception as e:  # noqa: BLE001
            ok, msg = False, "CRASH %s: %s" % (type(e).__name__, e)
        allok &= bool(ok)
        print("| %s | %s | %s |" % (name, "PASS" if ok else "FAIL", msg))
    print("\nALL PASS" if allok else "\nSOME FAIL")
    return 0 if allok else 1


if __name__ == "__main__":
    sys.exit(main())
