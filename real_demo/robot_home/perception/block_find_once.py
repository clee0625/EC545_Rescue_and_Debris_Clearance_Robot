#!/usr/bin/env python3
"""block_find_once.py - grab ONE depth frame from the LanderPi camera, look up the camera pose with TF, run
block_find.find_blocks() and print the blocks it sees and how many. Saves the frame (npz) first. It only listens:
nothing is commanded. Same pattern and topics as estimate_once.py.

Sim (WSL terminal 3, sim playing, bridge running):
    RUST_LOG=off python3 block_find_once.py --sim-time --truth /mnt/c/isaacsim/EC545/simulation/isaacsim/arena_truth_v2.json
Real robot (container):
    python3 block_find_once.py

--truth (sim only) compares with the arena file build_arena_v2.py wrote: which blocks were found, how far off, and
how many of those the camera could see. The robot's place in the arena = the start pose stored in that file + odom,
which is right while odom still counts from that start pose (Play, then run this before or after driving).
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from block_find import MAX_RANGE, find_blocks                       # noqa: E402
from estimate_once import NS, img_to_np, quat_to_T, to_optical      # noqa: E402

MATCH = 0.05            # m: a found block within this of a true block's centre is that block


def compare(blocks, truth, odom, K, T, T_out, shape_hw, max_range):
    """blocks (pos in base_link) against the arena truth. odom = (x, y, yaw) of the robot since the start pose.
    Returns (rows, summary): one row per true block + the extra detections."""
    sx, sy, syaw = truth["robot_start_world"]
    syaw = math.radians(syaw)
    rx = sx + odom[0] * math.cos(syaw) - odom[1] * math.sin(syaw)
    ry = sy + odom[0] * math.sin(syaw) + odom[1] * math.cos(syaw)
    ryaw = syaw + odom[2]
    cam = np.linalg.inv(T)                                 # camera optical <- base_footprint
    foot = np.linalg.inv(T_out)                            # base_footprint <- base_link
    used, rows = set(), []
    for tb in truth["blocks"]:
        dx, dy = tb["world_xy"][0] - rx, tb["world_xy"][1] - ry
        bl = np.array([dx * math.cos(ryaw) + dy * math.sin(ryaw), -dx * math.sin(ryaw) + dy * math.cos(ryaw)])
        hgt = tb["size_m"][2] if tb["shape"] == "box" else tb["size_m"][1]
        pc = cam @ foot @ np.array([bl[0], bl[1], T_out[2, 3] + hgt / 2, 1.0])    # centre: half its height above the floor
        rng = float(pc[2])                                 # depth along the camera axis, the same measure max_range cuts
        uu, vv = (K[0, 0] * pc[0] / pc[2] + K[0, 2], K[1, 1] * pc[1] / pc[2] + K[1, 2]) if pc[2] > 0 else (-1, -1)
        in_image = pc[2] > 0 and 0 <= uu < shape_hw[1] and 0 <= vv < shape_hw[0]
        best = min(((float(np.hypot(b["pos"][0] - bl[0], b["pos"][1] - bl[1])), i) for i, b in enumerate(blocks)
                    if i not in used), default=(None, None))
        hit = best[0] is not None and best[0] <= MATCH
        if hit:
            used.add(best[1])
        rows.append(dict(name=tb["name"], lane=tb["lane"], size=tb["size_m"], shape=tb["shape"], base_xy=bl.tolist(),
                         range_m=rng, in_image=bool(in_image), in_range=rng <= max_range,
                         found=hit, err=best[0] if hit else None, seen=blocks[best[1]] if hit else None))
    exp = [r for r in rows if r["in_image"] and r["in_range"]]
    errs = [r["err"] for r in rows if r["found"]]
    summary = dict(expected=len(exp), expected_found=sum(r["found"] for r in exp), found=len(errs),
                   extra=len(blocks) - len(used), err_mean=float(np.mean(errs)) if errs else None,
                   err_max=float(np.max(errs)) if errs else None, robot_world=[rx, ry, math.degrees(ryaw)])
    return rows, summary


class Grab(Node):
    def __init__(self, sim_time):
        super().__init__("block_find_once", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, sim_time)])
        self.depth = self.info = self.odom = None
        self.create_subscription(Image, NS + "/depth0/image_raw", lambda m: setattr(self, "depth", m), 2)
        self.create_subscription(CameraInfo, NS + "/depth0/camera_info", lambda m: setattr(self, "info", m), 2)
        self.create_subscription(Odometry, "odom", lambda m: setattr(self, "odom", m), 2)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim-time", action="store_true", help="use /clock (Isaac Sim)")
    ap.add_argument("--base", default="base_footprint", help="frame with the floor at z = 0")
    ap.add_argument("--out-frame", default="base_link", help="frame for pos / heading_out_deg")
    ap.add_argument("--cam-frame", default="auto", choices=("auto", "optical", "body"), help="axis convention of the depth frame")
    ap.add_argument("--out", default="perception_frames", help="folder for the saved frame")
    ap.add_argument("--max-range", type=float, default=MAX_RANGE, help="m from the camera; farther depth is ignored")
    ap.add_argument("--truth", default=None, help="arena_truth_v2.json from build_arena_v2.py (sim only)")
    a = ap.parse_args()
    rclpy.init()
    n = Grab(a.sim_time)
    t0, T = time.time(), None
    while time.time() - t0 < 15.0:
        rclpy.spin_once(n, timeout_sec=0.1)
        if n.depth is None or n.info is None or (a.truth and n.odom is None):
            continue
        try:
            tr = n.tf.lookup_transform(a.base, n.depth.header.frame_id, Time())
            to = n.tf.lookup_transform(a.out_frame, a.base, Time())
            T = quat_to_T(tr.transform.translation, tr.transform.rotation)
            T_out = quat_to_T(to.transform.translation, to.transform.rotation)
            break
        except Exception as e:  # noqa: BLE001
            last = str(e)
    if T is None:
        have = dict(depth=n.depth is not None, info=n.info is not None, odom=n.odom is not None)
        sys.exit(f"[BLK] no complete frame + TF within 15 s: {have} {locals().get('last', '')}")
    depth = img_to_np(n.depth)
    K = np.array(n.info.k, float).reshape(3, 3)
    enc = n.depth.encoding
    T_raw = T
    T, conv = to_optical(T_raw, a.cam_frame)

    os.makedirs(a.out, exist_ok=True)                    # save first: a failed run still leaves the frame
    stamp = time.strftime("%H%M%S")
    np.savez_compressed(os.path.join(a.out, f"block_{stamp}.npz"), depth=depth, K=K, T=T, T_raw=T_raw, T_out=T_out,
                        encoding=enc, frame=n.depth.header.frame_id)
    print(f"[BLK] saved {a.out}/block_{stamp}.npz", flush=True)
    print(f"[BLK] depth {enc} {depth.shape} | K fx {K[0, 0]:.1f} fy {K[1, 1]:.1f} | camera frame: {conv} | camera in "
          f"{a.base}: xyz {np.round(T[:3, 3], 3).tolist()}, looking along {np.round(T[:3, 2], 2).tolist()}", flush=True)

    t1 = time.time()
    blocks, note = find_blocks(depth, K, T, enc, T_out_base=T_out, out_frame=a.out_frame, max_range=a.max_range)
    rej = ", ".join(f"{k} {v}" for k, v in sorted(note["rejected"].items())) or "none"
    print(f"[BLK] floor: {note['floor']} | {note['groups']} groups above the floor | rejected: {rej} | "
          f"{1000 * (time.time() - t1):.0f} ms", flush=True)
    if note["floor"] != "fitted":
        print(f"[BLK] WARNING: no floor plane could be fitted, heights are from the TF alone (less exact)", flush=True)
    print(f"[BLK] COUNT: {len(blocks)} block(s) within {a.max_range:.1f} m of the camera, nearest first ({a.out_frame}):", flush=True)
    for i, b in enumerate(blocks):
        print(f"[BLK]  {i + 1:2d}  x {b['pos'][0]:+.3f}  y {b['pos'][1]:+.3f} m | {1000 * b['length']:3.0f} x "
              f"{1000 * b['width']:3.0f} x {1000 * b['height']:3.0f} mm | {b['shape']:<14s} {b['shape_conf']:<3s} | "
              f"heading {b['heading_out_deg']:5.1f} deg{'' if b['heading_ok'] else ' (n/a)'} | {b['n_points']} points", flush=True)

    if a.truth:
        truth = json.load(open(a.truth))
        p, q = n.odom.pose.pose.position, n.odom.pose.pose.orientation
        odom = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        rows, s = compare(blocks, truth, odom, K, T, T_out, depth.shape, a.max_range)
        print(f"[BLK] truth: seed {truth['seed']}, {len(rows)} blocks | odom x {odom[0]:+.3f} y {odom[1]:+.3f} m yaw "
              f"{math.degrees(odom[2]):+.1f} deg since the start pose", flush=True)
        for r in rows:
            where = "" if r["in_image"] and r["in_range"] else (" (outside the image)" if not r["in_image"] else " (beyond the range)")
            size = " x ".join(f"{1000 * v:.0f}" for v in r["size"])
            if r["found"]:
                s_ = r["seen"]
                res = f"FOUND  off by {1000 * r['err']:4.1f} mm | seen as {1000 * s_['length']:.0f} x {1000 * s_['width']:.0f} x {1000 * s_['height']:.0f} mm"
            else:
                res = "not found" + where
            print(f"[BLK]  {r['name']:<24s} {r['lane']:<4s} {r['shape']:<8s} {size:>12s} mm | depth {r['range_m']:.2f} m | {res}", flush=True)
        em = "-" if s["err_mean"] is None else f"mean {1000 * s['err_mean']:.1f} mm, max {1000 * s['err_max']:.1f} mm"
        print(f"[BLK] RESULT: found {s['expected_found']} of the {s['expected']} blocks the camera could see (in the image, within "
              f"{a.max_range:.1f} m) | {s['found']} found in all | position error {em} | detections that match no block: {s['extra']}", flush=True)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
