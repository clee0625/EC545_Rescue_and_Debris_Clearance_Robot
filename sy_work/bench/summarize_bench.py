#!/usr/bin/env python3
"""
summarize_bench.py - table per object and offset from every bench_*.csv written by bench_grasp.py.
Runs anywhere (python3, standard library only):  python3 summarize_bench.py [folder]   (default: this script's folder)
Outcome per trial = the user's entry (user_saw) when it is one of the known outcomes, else the script's automatic one.
"""
import csv
import glob
import os
import sys
from collections import defaultdict

TRUE_MM = {"A": (43, 23, 18), "B": (56, 25, 18), "C": (40, 40, 40)}   # L, W, H mm (same as bench_grasp.py)
FAILS = ("no_touch", "no_press", "pushed_on_top", "wrong_direction", "lost_in_lift", "not_seen", "no_ik", "no_reading")


def num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def mean(xs):
    xs = [x for x in xs if x is not None]
    return (sum(xs) / len(xs)) if xs else None


def fmt(x, d=1):
    return "-" if x is None else ("%.*f" % (d, x))


def main():
    folder = sys.argv[1] if len(sys.argv) > 1 else os.path.dirname(os.path.abspath(__file__))
    files = sorted(glob.glob(os.path.join(folder, "bench_*.csv")))
    if not files:
        sys.exit("no bench_*.csv in " + folder)
    groups = defaultdict(list)
    for p in files:
        with open(p, newline="") as f:
            for r in csv.DictReader(f):
                if not r.get("tag"):
                    continue
                if r.get("note", "").startswith("look only"):
                    r["_lookonly"] = True
                groups[(r["tag"], num(r.get("offset_cm")) or 0.0)].append(r)
    print("files: %d (%s)" % (len(files), ", ".join(os.path.basename(p) for p in files)))
    print()
    head = ["tag", "offset_cm", "tries", "held", "held_%", "mean_touch", "mean_hold", "lift_ok"] + list(FAILS) + ["other"]
    print("| " + " | ".join(head) + " |")
    print("|" + "---|" * len(head))
    for (tag, off), rows in sorted(groups.items()):
        grasp = [r for r in rows if not r.get("_lookonly")]
        outs = []
        for r in grasp:
            u = (r.get("user_saw") or "").strip()
            outs.append(u if u in FAILS or u == "held" else (r.get("outcome") or "").strip())
        held = sum(o == "held" for o in outs)
        cnt = {k: sum(o == k for o in outs) for k in FAILS}
        other = len(outs) - held - sum(cnt.values())
        lift = [num(r.get("lift_ok")) for r in grasp]
        cells = [tag, "%+.1f" % off, str(len(grasp)), str(held), fmt(100.0 * held / len(grasp), 0) if grasp else "-",
                 fmt(mean(num(r.get("touch_pulse")) for r in grasp), 0), fmt(mean(num(r.get("hold_pulse")) for r in grasp), 0),
                 "%d/%d" % (sum(1 for x in lift if x == 1), sum(1 for x in lift if x is not None))]
        cells += [str(cnt[k]) for k in FAILS] + [str(other)]
        print("| " + " | ".join(cells) + " |")
    print()
    print("camera size error (estimate - true, mm; every trial with a sighting, look-only runs included):")
    print("| tag | offset_cm | n | true L x W x H | mean est L | mean est W | mean est H | err L | err W | err H |")
    print("|---|---|---|---|---|---|---|---|---|---|")
    for (tag, off), rows in sorted(groups.items()):
        seen = [r for r in rows if num(r.get("est_L_mm"))]
        tl = TRUE_MM.get(tag) or tuple(num(seen[0].get(k)) for k in ("true_L_mm", "true_W_mm", "true_H_mm")) if seen else TRUE_MM.get(tag)
        eL, eW, eH = (mean(num(r.get(k)) for r in seen) for k in ("est_L_mm", "est_W_mm", "est_H_mm"))
        err = [None if (e is None or t is None) else e - t for e, t in zip((eL, eW, eH), tl or (None, None, None))]
        print("| %s | %+.1f | %d | %s | %s | %s | %s | %s | %s | %s |" % (
            tag, off, len(seen), "x".join(fmt(t, 0) for t in (tl or (None, None, None))), fmt(eL), fmt(eW), fmt(eH),
            fmt(err[0]), fmt(err[1]), fmt(err[2])))


if __name__ == "__main__":
    main()
