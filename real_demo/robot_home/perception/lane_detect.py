#!/usr/bin/env python3
"""lane_detect.py - find the EC545 lane from the LanderPi arm camera (RGB + depth): blue lane lines, the purple target
crossing, the blue start line. Classical (no learned model), same camera topics in Isaac Sim and on the real robot.
It only listens: nothing is commanded.

    detect_lane(rgb, depth, K, T_base_cam, encoding) -> dict      (numpy only; the mission / FSM can import it)

Pipeline (one frame):
  1. back-project every pixel with depth to base_footprint (TF), fit the floor plane (estimate.floor_plane)
  2. colour masks in HSV, keeping only pixels ON the floor (|height| < TAPE_H): tape, not cubes
  3. per colour, RANSAC line fits on the floor points (x forward, y left), up to MAX_LINES lines
  4. lines within ALONG_DEG of the robot's heading run ALONG the lane; within CROSS_DEG of sideways CROSS it
  5. lane = the nearest blue along-line on the left + on the right: centre offset, heading, width.
     One line only -> centre from the nominal width (flag 'one_line').
     target = the purple cross-line: how far ahead it crosses the robot's x axis.
     green tape is detected and IGNORED (the real floor has green lines inside and beside the lane)

Output (metres / degrees, base_footprint: x forward, y left):
  lane_ok, lane_offset (lane centre minus robot, + = lane is to the robot's LEFT), lane_heading_deg (+ = lane turns
  left), lane_width, left_y / right_y (each line at x_ref), target_x (purple crossing ahead), far_x (blue line at the
  target box's far end), start_x (blue start line),
  n_blue / n_purple / n_green (floor pixels), lines (every fitted line), flags

Run:
  Sim (WSL, sim playing, bridge running):  RUST_LOG=off python3 lane_detect.py --sim-time
      + automatic check against the scene's ground truth (robot not moved since build_arena.py):
                                           RUST_LOG=off python3 lane_detect.py --sim-time --truth <path>/arena_truth.json
  Real robot (container):                  python3 lane_detect.py
  Offline, on a frame saved by estimate_once.py / --save:   python3 lane_detect.py --npz frame_123456.npz
  Repeat every 0.5 s:                      ... --loop 0.5
Tuning values marked (choice) are starting values: check on sim frames and on the real floor.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time

import numpy as np

from estimate import COLORS, back_project, depth_m, floor_plane, rgb_to_hsv

LANE_COLORS = {  # name: ([(h_lo, h_hi)], s_min, v_min), H 0..180 like OpenCV
    "blue": (COLORS["blue"][1], COLORS["blue"][2], COLORS["blue"][3]),      # same as the cube detector
    "purple": ([(131, 165)], 80, 40),                                         # (choice) sim purple ~138
    "green": (COLORS["green"][1], COLORS["green"][2], COLORS["green"][3]),
}
# 2026-11-22 (CJ): the lane's side lines can be YELLOW tape. Environment variable LANE_COLOR=yellow switches the lane
# lines to yellow; unset (or blue) = exactly the old behaviour (yellow is then not even looked for). The start line stays
# blue and the target line purple. Yellow range from the robot's own camera (tape_test/lane_223346.npz): tape H 21-24,
# S 140-196, V 142-174; floor S 4-26; red tape/cubes H 0-8 / 172-180; green H 50-63.
YELLOW = ([(15, 35)], 100, 80)
LANE_COLOR = os.environ.get("LANE_COLOR", "blue").strip().lower()
if LANE_COLOR not in ("blue", "yellow"):
    raise SystemExit("LANE_COLOR must be blue or yellow, got %r" % LANE_COLOR)
if LANE_COLOR == "yellow":
    LANE_COLORS["yellow"] = YELLOW          # last in the dict: the fits of the other colours are unchanged
TAPE_H = 0.008        # m, |height above the floor plane| for tape pixels (cubes are 30 mm tall) (choice)
OBJ_H = 0.015         # m (2026-12-07): a pixel this high above the floor belongs to an object standing on it
OBJ_RING = 8          # px at 640 px image width (2026-12-07, CJ: the YELLOW printed block was not picked; lane detection
                      # is colour-based): tape-coloured pixels this close to an object are NOT tape. The colour and depth
                      # images are a few px apart (~4 px measured 2026-12-05), so a yellow object's outline gets floor depth;
                      # in yellow mode such pixels could bend the lane fit or be read as a cross line (= the target).
MAX_RANGE = 2.0       # m from the camera (choice)
LINE_TOL = 0.015      # m, RANSAC inlier distance (tape is ~2.4-4 cm wide) (choice)
MIN_INLIERS = 40      # points for a line (choice)
MAX_LINES = 4
RANSAC_ITERS = 200
ALONG_DEG = 35.0      # |angle to robot x| below this: runs along the lane
CROSS_DEG = 55.0      # above this: crosses the lane
LANE_W_NOM = 0.40     # m, nominal lane width (measured 39-41 cm tape centre to tape centre)
LANE_W_OK = (0.30, 0.50)   # plausible measured width
MIN_LANE_LINE = 0.06  # m, a blue along-line must be at least this long (a 30 mm cube base is <= 0.043) to count as a lane line (2026-11-19: a short
                      # blue fit 13.5 cm from the real line - a cube's base or a placed cube - made a 0.13 m "lane")
X_REF = None          # m ahead where lane offsets are read; None = middle of the seen blue points


def _mask(hsv, color):
    hues, s_min, v_min = LANE_COLORS[color]
    h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    m = np.zeros(h.shape, bool)
    for lo, hi in hues:
        m |= (h >= lo) & (h <= hi)
    return m & (s >= s_min) & (v >= v_min)


def fit_lines(xy, rng, tol=LINE_TOL, min_inl=MIN_INLIERS, max_lines=MAX_LINES):
    """Sequential RANSAC on 2-D points. Returns lines: dict(p centroid, d unit direction, n inliers, s0/s1 extent,
    angle_deg in (-90, 90] relative to x), strongest first."""
    out, pts = [], xy.copy()
    if len(pts) > 6000:
        pts = pts[rng.choice(len(pts), 6000, replace=False)]
    for _ in range(max_lines):
        if len(pts) < min_inl:
            break
        best, best_n = None, 0
        for _ in range(RANSAC_ITERS):
            a, b = pts[rng.choice(len(pts), 2, replace=False)]
            d = b - a
            L = np.hypot(*d)
            if L < 0.05:
                continue
            nrm = np.array([-d[1], d[0]]) / L
            inl = np.abs((pts - a) @ nrm) < tol
            n = int(inl.sum())
            if n > best_n:
                best, best_n = inl, n
        if best is None or best_n < min_inl:
            break
        q = pts[best]
        c = q.mean(0)
        _, _, vt = np.linalg.svd(q - c, full_matrices=False)
        d = vt[0] / np.linalg.norm(vt[0])
        if d[0] < 0 or (abs(d[0]) < 1e-9 and d[1] < 0):
            d = -d
        nrm = np.array([-d[1], d[0]])
        inl = np.abs((pts - c) @ nrm) < tol                  # re-collect with the refined line
        q = pts[inl]
        s = (q - c) @ d
        ang = math.degrees(math.atan2(d[1], d[0]))
        ang = (ang + 90.0) % 180.0 - 90.0
        out.append({"p": c, "d": d, "n": int(inl.sum()), "s0": float(s.min()), "s1": float(s.max()), "angle_deg": ang})
        pts = pts[~inl]
    return out


def y_at(line, x):
    """Lateral position of an along-line at distance x ahead."""
    p, d = line["p"], line["d"]
    return float(p[1] + (x - p[0]) * d[1] / d[0])


def x_at_axis(line):
    """Where a cross-line meets the robot's x axis (y = 0)."""
    p, d = line["p"], line["d"]
    if abs(d[1]) < 1e-6:
        return float("nan")
    return float(p[0] - p[1] * d[0] / d[1])


def kind(line):
    a = abs(line["angle_deg"])
    return "along" if a < ALONG_DEG else "cross" if a > CROSS_DEG else "diagonal"


def _dilate(m, r):
    """Square binary dilation by r px (numpy only, separable)."""
    out = m.copy()
    for k in range(1, r + 1):
        out[:, k:] |= m[:, :-k]
        out[:, :-k] |= m[:, k:]
    m2 = out.copy()
    for k in range(1, r + 1):
        out[k:, :] |= m2[:-k, :]
        out[:-k, :] |= m2[k:, :]
    return out


def detect_lane(rgb, depth, K, T, encoding="32FC1", seed=0):
    """rgb uint8 (H,W,3), depth (H,W), K 3x3, T 4x4 base_footprint <- camera OPTICAL frame (see estimate_once.to_optical)."""
    rng = np.random.default_rng(seed)
    flags = []
    d = depth_m(depth, encoding)
    valid = np.isfinite(d) & (d < MAX_RANGE)
    if rgb.shape[:2] != d.shape:
        return {"lane_ok": False, "flags": ["rgb and depth sizes differ"]}
    v, u = np.nonzero(valid)
    pc = back_project(valid, d, K)                       # same pixel order as np.nonzero(valid)
    pb = pc @ T[:3, :3].T + T[:3, 3]
    plane = floor_plane(pb)
    if plane is None:
        flags.append("no floor plane (TF / depth unit?) - using z")
        h = pb[:, 2]
    else:
        h = pb @ plane[0] + plane[1]
    hsv = rgb_to_hsv(rgb)
    tall = np.zeros(d.shape, bool)                       # 2026-12-07: pixels of objects standing on the floor ...
    tall[v[h > OBJ_H], u[h > OBJ_H]] = True
    near_obj = _dilate(tall, max(1, int(round(OBJ_RING * d.shape[1] / 640.0))))   # ... and a ring around them
    floor = (np.abs(h) < TAPE_H) & ~near_obj[v, u]
    res = {"flags": flags, "lines": []}
    found = {}
    pix = {}
    for color in LANE_COLORS:
        m = _mask(hsv, color)[v, u] & floor
        res["n_" + color] = int(m.sum())
        xy = pb[m, :2]
        pix[color] = (v[m], u[m])
        found[color] = fit_lines(xy, rng) if len(xy) >= MIN_INLIERS else []
        for ln in found[color]:
            res["lines"].append({"color": color, "kind": kind(ln), "angle_deg": round(ln["angle_deg"], 2), "n": ln["n"],
                                 "len": round(ln["s1"] - ln["s0"], 3),
                                 "p": [round(float(c), 4) for c in ln["p"]], "from_to_x": [
                                     round(float(ln["p"][0] + ln["s0"] * ln["d"][0]), 3),
                                     round(float(ln["p"][0] + ln["s1"] * ln["d"][0]), 3)]})
    along = [ln for ln in found[LANE_COLOR] if kind(ln) == "along" and ln["s1"] - ln["s0"] >= MIN_LANE_LINE]
    if along:
        xs = np.concatenate([[ln["p"][0] + ln["s0"] * ln["d"][0], ln["p"][0] + ln["s1"] * ln["d"][0]] for ln in along])
        x_ref = X_REF if X_REF is not None else float(np.median(xs))
        res["x_ref"] = round(x_ref, 3)
        ys = [(y_at(ln, x_ref), ln) for ln in along]
        left = min([t for t in ys if t[0] > 0], default=None, key=lambda t: t[0])
        right = max([t for t in ys if t[0] <= 0], default=None, key=lambda t: t[0])
        if left and right:
            head = math.degrees(math.atan2(left[1]["d"][1] * left[1]["n"] + right[1]["d"][1] * right[1]["n"],
                                           left[1]["d"][0] * left[1]["n"] + right[1]["d"][0] * right[1]["n"]))
            width = (left[0] - right[0]) * math.cos(math.radians(head))
            res.update(lane_ok=True, left_y=round(left[0], 4), right_y=round(right[0], 4),
                       lane_offset=round((left[0] + right[0]) / 2, 4), lane_heading_deg=round(head, 2),
                       lane_width=round(width, 4))
            if not LANE_W_OK[0] <= width <= LANE_W_OK[1]:
                flags.append("lane width %.2f m outside %s: wrong pair of lines?" % (width, LANE_W_OK))
                res["lane_ok"] = False
        else:
            one = left or right
            sgn = -1 if left else 1
            head = one[1]["angle_deg"]
            res.update(lane_ok=True, lane_offset=round(one[0] + sgn * LANE_W_NOM / 2 / math.cos(math.radians(head)), 4),
                       lane_heading_deg=round(head, 2), lane_width=None,
                       left_y=round(left[0], 4) if left else None, right_y=round(right[0], 4) if right else None)
            flags.append("one_line (%s only): centre from the nominal %.2f m width" % ("left" if left else "right", LANE_W_NOM))
    else:
        res["lane_ok"] = False
        flags.append("no %s line along the robot's heading" % LANE_COLOR)
    cross_p = [ln for ln in found["purple"] if kind(ln) == "cross"]
    if LANE_COLOR == "yellow":      # 2026-11-22 (CJ): all-yellow floor, no purple: a yellow line ACROSS the lane is the target
        cross_p += [ln for ln in found["yellow"] if kind(ln) == "cross"]     # (a yellow START line too: clear_lane_v5b TARGET_MIN)
    xs = [x_at_axis(ln) for ln in cross_p]
    xs = [x for x in xs if np.isfinite(x) and x > 0]
    res["target_x"] = round(min(xs), 4) if xs else None
    cross_b = [ln for ln in found["blue"] if kind(ln) == "cross"]
    xb = [x for x in (x_at_axis(ln) for ln in cross_b) if np.isfinite(x)]
    tx = res["target_x"]
    far = [x for x in xb if tx is not None and x > tx + 0.10]          # blue line past the purple one: target's far end
    start = [x for x in xb if x not in far]
    res["start_x"] = round(min(start, key=abs), 4) if start else None
    res["far_x"] = round(min(far), 4) if far else None
    res["_pix"] = pix
    return res


# ---------- mission helpers (cubes vs lane) ----------
def lane_lines(lane):
    """The fitted left/right blue lines (dicts with p, d) used for the in-lane test, from detect_lane's 'lines'."""
    out = {}
    for ln in lane.get("lines", []):
        if ln["color"] != LANE_COLOR or ln["kind"] != "along" or ln.get("len", 1.0) < MIN_LANE_LINE:
            continue
        a = math.radians(ln["angle_deg"])
        line = {"p": np.array(ln["p"]), "d": np.array([math.cos(a), math.sin(a)])}
        y = y_at(line, lane.get("x_ref", 0.5))
        if y > 0 and ("left" not in out or y < out["left"][0]):
            out["left"] = (y, line)
        if y <= 0 and ("right" not in out or y > out["right"][0]):
            out["right"] = (y, line)
    return {k: v[1] for k, v in out.items()}


def lane_lines_all(lane):
    """every blue line running along the robot's heading in a detect_lane result (dicts with p, d)"""
    out = []
    for ln in lane.get("lines", []):
        if ln["color"] == LANE_COLOR and ln["kind"] == "along":
            a = math.radians(ln["angle_deg"])
            out.append({"p": np.array(ln["p"]), "d": np.array([math.cos(a), math.sin(a)])})
    return out


def in_lane(cube_xy_footprint, lines):
    """Cube between the lines at its own distance (one line seen: within the nominal width of it)."""
    x, y = cube_xy_footprint
    L, R = lines.get("left"), lines.get("right")
    if L and R:
        return y_at(R, x) < y < y_at(L, x)
    if L:
        return y_at(L, x) - LANE_W_NOM < y < y_at(L, x)
    if R:
        return y_at(R, x) < y < y_at(R, x) + LANE_W_NOM
    return False


def pick_cube(lane, cubes, T_out):
    """Nearest cube inside the lane (positions in base_link; the lane is in base_footprint)."""
    lines = lane_lines(lane)
    inv = np.linalg.inv(T_out)
    best = None
    for c in cubes:
        pb = inv[:3, :3] @ np.array(c["pos"]) + inv[:3, 3]           # base_link -> base_footprint
        c["in_lane"] = bool(lines) and in_lane(pb[:2], lines)
        c["pos_fp"] = pb
        if c["in_lane"] and (best is None or pb[0] < best["pos_fp"][0]):
            best = c
    return best, lines


def truth_in_robot(truth, robot=None, x_ref=0.5):
    """Expected values from build_arena.py's arena_truth.json, for a robot at world pose (x, y, yaw_deg)
    (default: its start pose, i.e. robot not moved since the scene was built)."""
    rx, ry, ryaw = robot if robot is not None else truth["robot_start_world"]
    c, s = math.cos(math.radians(ryaw)), math.sin(math.radians(ryaw))

    def tr(p):
        dx, dy = p[0] - rx, p[1] - ry
        return np.array([c * dx + s * dy, -s * dx + c * dy])

    L = {k: [tr(p) for p in v] for k, v in truth["lines_world"].items()}

    def line(k):
        p0, p1 = L[k]
        d = (p1 - p0) / np.linalg.norm(p1 - p0)
        if d[0] < 0:
            d = -d
        return {"p": (p0 + p1) / 2, "d": d}

    lb, rb = line("left_blue"), line("right_blue")
    yl, yr = y_at(lb, x_ref), y_at(rb, x_ref)
    head = math.degrees(math.atan2(lb["d"][1] + rb["d"][1], lb["d"][0] + rb["d"][0]))
    return {"left_y": yl, "right_y": yr, "lane_offset": (yl + yr) / 2, "lane_heading_deg": head,
            "lane_width": (yl - yr) * math.cos(math.radians(head)),
            "target_x": x_at_axis(line("purple_cross")), "start_x": x_at_axis(line("start_blue")),
            "far_x": x_at_axis(line("far_blue"))}


def compare(res, exp):
    rows = []
    for k, unit, tol in (("lane_offset", "m", 0.02), ("lane_heading_deg", "deg", 2.0), ("lane_width", "m", 0.03),
                         ("left_y", "m", 0.02), ("right_y", "m", 0.02), ("target_x", "m", 0.03), ("start_x", "m", 0.03),
                         ("far_x", "m", 0.03)):
        got, want = res.get(k), exp.get(k)
        if got is None:
            rows.append(f"  {k:17s} expected {want:+.3f} {unit}: NOT DETECTED")
            continue
        err = got - want
        rows.append(f"  {k:17s} got {got:+.3f}  expected {want:+.3f}  error {err:+.3f} {unit}  "
                    f"{'ok' if abs(err) <= tol else 'CHECK'} (tol {tol})")
    return rows


def fmt(res):
    if not res.get("lane_ok") and "lane_offset" not in res:
        return "[LANE] no lane | " + "; ".join(res.get("flags", []))
    w = res.get("lane_width")
    s = (f"[LANE] offset {res['lane_offset']:+.3f} m (+ = lane to the left) | heading {res['lane_heading_deg']:+.1f} deg | "
         f"width {('%.3f m' % w) if w is not None else '-'} | left {res.get('left_y')} right {res.get('right_y')} at x "
         f"{res.get('x_ref')} m")
    s += f"\n[LANE] target (purple) {res['target_x'] if res['target_x'] is not None else 'not seen'}" \
         f" m ahead | target far end (blue) {res['far_x'] if res['far_x'] is not None else 'not seen'} m" \
         f" | start line (blue) {res['start_x'] if res['start_x'] is not None else 'not seen'} m"
    s += f"\n[LANE] floor pixels blue {res['n_blue']} purple {res['n_purple']} green {res['n_green']} (green ignored)"
    if LANE_COLOR != "blue":
        s += f" | lane lines are {LANE_COLOR.upper()}: {res.get('n_' + LANE_COLOR)} floor pixels"
    if res.get("flags"):
        s += "\n[LANE] flags: " + "; ".join(res["flags"])
    return s


def overlay(rgb, res):
    """Copy of the image: blue tape pixels yellow, purple tape pixels white, green tape pixels black."""
    img = rgb.copy()
    for color, col in (("blue", (255, 230, 0)), ("purple", (255, 255, 255)), ("green", (0, 0, 0)), ("yellow", (255, 0, 255))):
        vv, uu = res["_pix"].get(color, ([], []))
        img[vv, uu] = col
    return img


def run_frame(rgb, depth, K, T, enc, a, stamp):
    t0 = time.perf_counter()
    res = detect_lane(rgb, depth, K, T, enc)
    print(fmt(res), flush=True)
    print("[LANE] processing time %.0f ms (on the robot this sets how fast it can steer)" % (
        1000 * (time.perf_counter() - t0)), flush=True)
    for ln in res.get("lines", []):
        print(f"[LANE]   {ln['color']:6s} {ln['kind']:8s} angle {ln['angle_deg']:+6.1f} deg  n {ln['n']:5d}  "
              f"x {ln['from_to_x'][0]:.2f}..{ln['from_to_x'][1]:.2f} m", flush=True)
    if a.truth:
        with open(a.truth) as f:
            truth = json.load(f)
        robot = tuple(a.robot_world) if a.robot_world else None
        exp = truth_in_robot(truth, robot, res.get("x_ref") or 0.5)
        print("[LANE] vs ground truth (%s):" % ("given robot pose" if robot else "robot at its start pose"), flush=True)
        for r in compare(res, exp):
            print("[LANE] " + r, flush=True)
    if a.save:
        from estimate_once import save_png
        os.makedirs(a.save, exist_ok=True)
        base = os.path.join(a.save, f"lane_{stamp}")
        np.savez_compressed(base + ".npz", rgb=rgb, depth=depth, K=K, T=T, encoding=enc)
        save_png(base + ".png", rgb)
        save_png(base + "_overlay.png", overlay(rgb, res))
        print(f"[LANE] saved {base}.npz / .png / _overlay.png", flush=True)
    return res


def main():
    ap = argparse.ArgumentParser(description="EC545 lane detector (listens only)")
    ap.add_argument("--sim-time", action="store_true", help="use /clock (Isaac Sim)")
    ap.add_argument("--base", default="base_footprint", help="floor frame (z = 0)")
    ap.add_argument("--cam-frame", default="auto", choices=("auto", "optical", "body"))
    ap.add_argument("--npz", help="offline: run on a saved frame instead of ROS")
    ap.add_argument("--truth", help="arena_truth.json from build_arena.py (sim): print errors")
    ap.add_argument("--robot-world", nargs=3, type=float, metavar=("X", "Y", "YAW_DEG"),
                    help="robot world pose for --truth if it moved since the scene was built")
    ap.add_argument("--save", help="folder: save frame + overlay png")
    ap.add_argument("--loop", type=float, default=0.0, help="repeat every N seconds (0 = once)")
    a = ap.parse_args()

    if a.npz:
        z = np.load(a.npz, allow_pickle=False)
        enc = str(z["encoding"]) if "encoding" in z else "32FC1"
        run_frame(z["rgb"], z["depth"], z["K"], z["T"], enc, a, time.strftime("%H%M%S"))
        return

    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_ros import Buffer, TransformListener
    from estimate_once import NS, img_to_np, quat_to_T, to_optical

    class Grab(Node):
        def __init__(self):
            super().__init__("lane_detect", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, a.sim_time)])
            self.rgb = self.depth = self.info = None
            self.create_subscription(Image, NS + "/rgb0/image", lambda m: setattr(self, "rgb", m), 2)
            self.create_subscription(Image, NS + "/depth0/image_raw", lambda m: setattr(self, "depth", m), 2)
            self.create_subscription(CameraInfo, NS + "/depth0/camera_info", lambda m: setattr(self, "info", m), 2)
            self.tf = Buffer()
            self.tfl = TransformListener(self.tf, self)

    rclpy.init()
    n = Grab()
    try:
        while True:
            n.rgb = n.depth = None
            t0, T, last = time.time(), None, ""
            while time.time() - t0 < 15.0:
                rclpy.spin_once(n, timeout_sec=0.1)
                if n.rgb is None or n.depth is None or n.info is None:
                    continue
                try:
                    tr = n.tf.lookup_transform(a.base, n.depth.header.frame_id, Time())
                    T = quat_to_T(tr.transform.translation, tr.transform.rotation)
                    break
                except Exception as e:  # noqa: BLE001
                    last = str(e)
            if T is None:
                sys.exit(f"[LANE] no complete frame + TF within 15 s {last}")
            T, conv = to_optical(T, a.cam_frame)
            K = np.array(n.info.k, float).reshape(3, 3)
            run_frame(img_to_np(n.rgb), img_to_np(n.depth), K, T, n.depth.encoding, a, time.strftime("%H%M%S"))
            if a.loop <= 0:
                break
            time.sleep(a.loop)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
