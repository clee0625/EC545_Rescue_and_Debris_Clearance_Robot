#!/usr/bin/env python3
"""test_regrip.py (SY, TASK_229 STEP 3) - offline test of the re-grip decision, python only (no ROS, no robot).

The REAL code is taken from the two files (not a re-typed copy):
  * wrist_step(): the whole function, cut out with ast from the file;
  * the re-grip loop of track_pick(): the source lines from `widths, q5_first = ...` down to the `return True, cz`
    after the lift, cut out of the file text and wrapped into a function;
  * constants (WIDE_MM, SAME_MM, SQUARE_TOL, CONTACT_REF, ...) read from the file's top-level assignments.
Stubs replace the robot: close_to_contact() returns scripted touches (a width in mm -> contact pulse with the file's
CONTACT_REF / CONTACT_PER_MM, or None = no contact), picker.send / read_arm do nothing, n.rec / n.reader are dummies.
Usage: python3 test_regrip.py [old_file] [new_file]   (defaults: clear_lane_v10_sy.py, clear_lane_v10_sy2.py here)
"""
import ast
import os
import sys
import textwrap

HERE = os.path.dirname(os.path.abspath(__file__))
CONSTS = ("WIDE_MM", "SAME_MM", "SQUARE_TOL", "CONTACT_REF", "CONTACT_PER_MM", "CONTACT_LIMIT", "GRIP_HOLD_MIN",
          "BLOCK_D2", "BLOCK_D4", "J2_OFFSET")


def load(path):
    src = open(path).read()
    tree = ast.parse(src)
    ns = {}
    for node in tree.body:                                   # constants (simple top-level assignments only)
        if isinstance(node, ast.Assign):
            names = [t.id for t in node.targets if isinstance(t, ast.Name)]
            tup = [e.id for t in node.targets if isinstance(t, ast.Tuple) for e in t.elts if isinstance(e, ast.Name)]
            if any(x in CONSTS for x in names + tup):
                exec(compile(ast.Module([node], []), path, "exec"), ns)
        if isinstance(node, ast.FunctionDef) and node.name == "wrist_step":
            exec(compile(ast.Module([node], []), path, "exec"), ns)
    lines = src.splitlines()
    a = next(i for i, l in enumerate(lines) if l.strip().startswith("widths, q5_first = []"))
    b = next(i for i in range(a, len(lines)) if lines[i].strip() == "return True, cz")
    body = textwrap.dedent("\n".join(lines[a:b + 1]))
    code = "def regrip(n, picker, mark, p_pre, p_grasp, color, cz, cube_o):\n" + textwrap.indent(body, "    ")
    exec(compile(code, path + " (re-grip loop, lines %d-%d)" % (a + 1, b + 1), "exec"), ns)
    return ns, (a + 1, b + 1)


class Obj:
    pass


def run_case(ns, touches, relooks=0):
    """touches: widths in mm (None = no contact), one per grip attempt. Returns (result, log lines, exception)."""
    log, it = [], iter(touches)
    n = Obj()
    n.rec, n.reader, n.regrip_relooks = None, object(), relooks
    picker = Obj()
    picker.send = lambda *a, **k: None
    n.send_nb = lambda *a, **k: None

    def close_to_contact(n_, picker_):
        w = next(it, None)
        if w is None:
            n_.grip_contact, n_.grip_note = None, ""
            return False, ns["CONTACT_LIMIT"] - 2, 30.0, ns["CONTACT_LIMIT"]
        c = ns["CONTACT_REF"] - (w - 30.0) * ns["CONTACT_PER_MM"]
        n_.grip_contact, n_.grip_note = c, "touched at %d, pressing" % c
        return True, c + 1, 30.0, c + 25
    PKs = Obj()
    PKs.T_DOWN, PKs.GRIP_OPEN, PKs.GRIP_CLOSE, PKs.T_CLOSE, PKs.T_LIFT = 0.5, 201, 410, 0.5, 0.5
    ns.update(close_to_contact=close_to_contact, read_arm=lambda n_: None, PK=PKs, REAL=True,
              holding=lambda n_: (None, None, None))
    try:
        r = ns["regrip"](n, picker, lambda st, msg: log.append("[%s] %s" % (st, msg)),
                         [500, 250, 270, 250, 505], [504, 243, 269, 245, 505], "block", -0.039, (0.0, 0.0))
        return r, log, None
    except Exception as e:  # noqa: BLE001
        return None, log, "%s: %s" % (type(e).__name__, e)


CASES = [  # (name, touches, relooks before, expected NEW outcome)
    ("1 crash case 46.8 -> 51.3 -> no touch", [46.8, 51.3, None], 0, "picked, turned grip kept (square)"),
    ("2 54 -> 51 firm (TASK_226 run 4 obj 2)", [54.0, 51.0], 0, "picked, 51 kept"),
    ("3 30 mm first grip", [30.0], 0, "picked, no re-grip"),
    ("4 long block 52 along -> turned 25", [52.0, 25.0], 0, "picked, 25 kept (legit re-grip)"),
    ("5 52 then no touch on the turn", [52.0, None], 0, "back to LOOK (None), no crash"),
    ("6 = case 5 again for the same block", [52.0, None], 1, "first grip kept (no turn), picked"),
]


def outcome(r, err):
    if err:
        return "CRASH " + err
    if r is None:
        return "?"
    return {True: "picked", None: "back to LOOK"}.get(r[0], str(r[0]))


def main():
    old = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "clear_lane_v10_sy.py")
    new = sys.argv[2] if len(sys.argv) > 2 else os.path.join(HERE, "clear_lane_v10_sy2.py")
    (nso, lo), (nsn, ln) = load(old), load(new)
    print("old:", os.path.basename(old), "loop lines %d-%d" % lo, "| new:", os.path.basename(new), "loop lines %d-%d" % ln)
    print("constants new:", {k: nsn[k] for k in CONSTS if k in nsn})
    want = {"1": ("picked", "square"), "2": ("picked", "kept this grip (51"), "3": ("picked", None),
            "4": ("picked", "kept this grip (25"), "5": ("back to LOOK", "back to LOOK to find"), "6": ("picked", "first grip is kept")}
    allok = True
    for name, t, rl, exp in CASES:
        ro, logo, eo = run_case(load(old)[0], t, rl)      # a fresh namespace per case (the functions' globals)
        rn, logn, en = run_case(load(new)[0], t, rl)
        oo, on = outcome(ro, eo), outcome(rn, en)
        w_out, w_line = want[name[0]]
        ok = on == w_out and (w_line is None or any(w_line in x for x in logn)) and not en
        if name[0] == "3":
            ok = ok and not any("again" in x or "kept this grip" in x for x in logn)
        allok &= ok
        print("\n=== case %s | touches %s | relooks before %d" % (name, t, rl))
        print("  OLD: %s" % oo)
        for x in logo:
            print("       " + x)
        print("  NEW: %s  (expected: %s)  -> %s" % (on, exp, "PASS" if ok else "FAIL"))
        for x in logn:
            print("       " + x)
    print("\nALL PASS" if allok else "\nSOME FAIL")
    return 0 if allok else 1


if __name__ == "__main__":
    sys.exit(main())
