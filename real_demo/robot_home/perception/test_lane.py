#!/usr/bin/env python3
"""test_lane.py - synthetic test for lane_detect.detect_lane(): the build_arena.py layout drawn on a flat floor and
ray-cast from a camera pose, with the lane shifted / turned and the robot at several places along it.

    python3 test_lane.py
Synthetic depth is perfect and the colours are clean, so passing is necessary, not sufficient: next check Isaac Sim
frames (lane_detect.py --sim-time --truth ...) and the real floor.
"""
import math

import numpy as np

from estimate import estimate
from lane_detect import compare, detect_lane, pick_cube, truth_in_robot
from test_estimate import H, K, T_LOOK, W, hit_box, pitch_pose, rays

COL = {"floor": (200, 200, 195), "blue": (20, 40, 220), "purple": (115, 50, 160), "green": (20, 180, 40),
       "cube_blue": (20, 40, 220), "cube_red": (220, 20, 20)}
LANE_LEN, W0, W1, TL, TN, TF = 1.95, 0.39, 0.41, 0.40, 0.33, 0.41     # build_arena.py measured values
TB, TP = 0.024, 0.040


def arena_lines(ox, oy, yaw):
    """Tape segments (world = robot start frame) like build_arena.py: name -> (p0, p1, width, colour)."""
    c, s = math.cos(yaw), math.sin(yaw)
    w = lambda x, y: (ox + c * x - s * y, oy + s * x + c * y)  # noqa: E731
    hw0, hwL = W0 / 2, W1 / 2
    rf, lp, lpf = -hwL, -hwL + TN, -hwL + TF
    seg = {"start_blue": ((0, hw0 + 0.6), (0, -hw0 - 0.6), TB, "blue"),
           "left_blue": ((0, hw0), (LANE_LEN, hwL), TB, "blue"),
           "right_blue": ((0, -hw0), (LANE_LEN + TL, -hwL), TB, "blue"),
           "purple_cross": ((LANE_LEN, hwL + 0.6), (LANE_LEN, -hwL - 0.6), TP, "purple"),
           "purple_side": ((LANE_LEN, lp), (LANE_LEN + TL, lpf), TP, "purple"),
           "far_blue": ((LANE_LEN + TL, hwL + 0.6), (LANE_LEN + TL, -hwL - 0.6), TB, "blue"),
           "green_mid": ((0.10, -0.06), (1.40, -0.06), TB, "green")}
    return {k: (np.array(w(*a)), np.array(w(*b)), wd, col) for k, (a, b, wd, col) in seg.items()}


def render(T, lines, cubes):
    o, d = rays(T)
    t = np.where(d[..., 2] < -1e-6, -o[2] / np.where(d[..., 2] < -1e-6, d[..., 2], -1), np.inf)
    rgb = np.empty((H, W, 3), np.uint8)
    rgb[:] = COL["floor"]
    p = o + t[..., None] * d
    for a, b, wd, col in lines.values():                       # tape: distance to the segment < half width
        ab = b - a
        u = np.clip(((p[..., :2] - a) @ ab) / (ab @ ab), 0, 1)
        dist = np.linalg.norm(p[..., :2] - (a + u[..., None] * ab), axis=-1)
        rgb[(dist < wd / 2) & np.isfinite(t)] = COL[col]
    for (cx, cy), col in cubes:                                 # 30 mm cubes standing on the floor
        tc = hit_box(o, d, np.array([cx, cy, 0.015]), (0.03, 0.03, 0.03), 0.3)
        m = tc < t
        t = np.where(m, tc, t)
        rgb[m] = COL[col]
    depth = np.where(np.isfinite(t), t, 0).astype(np.float32)   # optical z (rays have z = 1)
    return rgb, depth


def to_robot(T, rx, ry, ryaw):
    """Camera pose given in the robot frame -> world, robot at (rx, ry, ryaw)."""
    c, s = math.cos(ryaw), math.sin(ryaw)
    M = np.eye(4)
    M[:2, :2] = [[c, -s], [s, c]]
    M[:2, 3] = [rx, ry]
    return M @ T


# camera pose in the sim boot/home pose: tf2_echo base_footprint depth_camera_link, Isaac Sim 2026-11-19
T_BOOT = np.array([[-0.006, -0.673, 0.740, 0.106], [-1.000, 0.002, -0.006, 0.0], [0.002, -0.740, -0.673, 0.242],
                   [0, 0, 0, 1]])


def test_cubes():
    """Which cube does the mission take? Cubes inside and outside the lane, boot-pose camera."""
    lines = arena_lines(0.30, 0.0, 0.0)
    cases = [  # cubes (x, y, colour) in the robot frame, expected pick (colour or None)
        ("in-lane red nearest, blue outside", [((0.55, 0.08), "cube_red"), ((0.60, -0.33), "cube_blue")], "red"),
        ("only cube is outside (right)", [((0.55, -0.31), "cube_blue")], None),
        ("only cube is outside (left)", [((0.58, 0.30), "cube_red")], None),
        ("two in lane: nearer wins", [((0.70, -0.05), "cube_blue"), ((0.50, 0.04), "cube_red")], "red"),
    ]
    ok = 0
    for name, cubes, want in cases:
        rgb, depth = render(T_BOOT, lines, cubes)
        lane = detect_lane(rgb, depth, K, T_BOOT, "32FC1")
        found = estimate(rgb, depth, K, T_BOOT, "32FC1", colors=["red", "green", "blue"])
        best, _ = pick_cube(lane, found, np.eye(4))
        got = best["color"] if best else None
        ok += got == want
        seen = ", ".join("%s (%.2f, %+.2f) %s" % (c["color"], c["pos_fp"][0], c["pos_fp"][1], "IN" if c["in_lane"] else "out")
                         for c in found)
        print(f"{'PASS' if got == want else 'FAIL'}  cubes | {name:36s} | picks {got} (want {want}) | seen: {seen}")
    return ok, len(cases)


def main():
    poses = {"boot pose (sim TF 2026-11-19)": T_BOOT, "LOOK (sim TF 2026-11-08)": T_LOOK, "45 deg down (made up)": pitch_pose(0.10, 0.30, 45)}
    cases = [  # lane origin (x ahead of the robot start, y, yaw deg), robot pose (x, y, yaw deg) in the same frame
        ("centred, at start", (0.30, 0.00, 0.0), (0.00, 0.00, 0.0)),
        ("lane 5 cm left, turned +5", (0.30, 0.05, 5.0), (0.00, 0.00, 0.0)),
        ("lane 4 cm right, turned -4", (0.30, -0.04, -4.0), (0.00, 0.00, 0.0)),
        ("robot 1.0 m in, 3 cm off", (0.30, 0.00, 0.0), (1.30, -0.03, 2.0)),
        ("robot 1.6 m in (target near)", (0.30, 0.00, 0.0), (1.60, 0.00, 0.0)),
    ]
    n_ok = n_all = 0
    for pname, Tcam in poses.items():
        for cname, (ox, oy, oyaw), (rx, ry, ryaw) in cases:
            lines = arena_lines(ox, oy, math.radians(oyaw))
            cubes = [((ox + 0.5, oy + 0.06), "cube_blue"), ((ox + 1.0, oy - 0.08), "cube_red")]
            rgb, depth = render(to_robot(Tcam, rx, ry, math.radians(ryaw)), lines, cubes)
            # the detector sees base_footprint <- camera; truth uses the same layout in "world"
            res = detect_lane(rgb, depth, K, Tcam, "32FC1")
            truth = {"robot_start_world": [0.0, 0.0, 0.0],
                     "lines_world": {k: [list(a), list(b)] for k, (a, b, _, _) in lines.items()}}
            exp = truth_in_robot(truth, (rx, ry, ryaw), res.get("x_ref") or 0.5)
            rows = compare(res, exp)
            bad = [r for r in rows if "CHECK" in r or ("NOT DETECTED" in r and "target_x" not in r and "start_x" not in r
                                                   and "far_x" not in r)]
            n_all += 1
            n_ok += not bad
            print(f"{'PASS' if not bad else 'FAIL'}  {pname:26s} | {cname:28s} | flags: {'; '.join(res.get('flags', [])) or '-'}")
            for r in rows:
                print("      " + r)
    c_ok, c_all = test_cubes()
    n_ok, n_all = n_ok + c_ok, n_all + c_all
    print(f"\n{n_ok}/{n_all} cases pass (target_x / start_x / far_x may be out of view: reported, not required)")


if __name__ == "__main__":
    main()
