#!/usr/bin/env python3
"""block_find.py - debris blocks of ANY colour from the depth image alone (v0, 2026-12-04; EC545 rescue demo).

Why: estimate.py finds objects by colour (red / green / blue, the largest blob of each = at most three). The demo's
debris is unpainted wooden blocks on a floor of nearly the same colour, and there are about ten of them. Here an object
is anything that stands up from the floor; colour is not used. geometry() from estimate.py still does the measuring, so
every block comes back with the same fields as estimate()'s objects.

    find_blocks(depth, K, T_base_cam, ...) -> (blocks, note)
        blocks  list of dicts, nearest first: pos / pos_b (centre, m), length, width, height, shape, heading_deg, ...
                (see estimate.py) + n_points, range_m (from the base origin), color = "block",
                edge (2026-12-05): True = it touches where the valid depth ends (cut off: its centre and size are wrong)
        note    floor ('fitted' | 'tf'), groups, rejected {reason: count}

Pipeline (one call per frame):
    1. every valid depth pixel -> point in the base frame (T_base_cam: base_footprint <- camera optical frame)
    2. fit the floor plane (estimate.floor_plane); height = distance above it (without a plane: the base frame's z)
    3. keep the points more than H_MIN above the floor
    4. group them on a CELL x CELL grid of the floor (cells that touch, corners included, are one object).
       On the floor, not in the image: a block behind another one stays a separate object.
    5. per group: reject if it has too few points, if its top is above H_BLOCK[1] (the rescue marker, a chair leg, a
       wall, the robot's own arm), below H_BLOCK[0] (noise, a cable, tape), or if its footprint is longer than SIZE_MAX
    6. geometry() on what is left

Not handled (v0): blocks that touch each other come back as ONE object (it is then usually rejected as too long);
of the robot's own body only the gripper jaws are masked out (MIN_RANGE); whether a block lies inside the lane is the mission's business, not this file's.
All thresholds are starting values (choice): only synthetic frames so far, no real-camera frame.
"""
from __future__ import annotations

import numpy as np

from estimate import MIN_POINTS, depth_m, floor_plane, geometry

H_MIN = 0.008            # m above the floor: lower points are floor (real-camera floor noise ~1 mm; carpet pile a few mm)
H_BLOCK = (0.015, 0.080)  # m: accepted height of an object's top (demo blocks are 25-40 mm tall)
SIZE_MAX = 0.12          # m: longest side of an accepted footprint (demo blocks: up to 60 mm)
CELL = 0.008             # m: grid for the grouping; blocks closer than about 2 cells edge to edge merge
MAX_RANGE = 1.5          # m from the camera, as in estimate.py (height error grows with distance)
EDGE_PX = 2              # px (of the image passed in): a detection this close to where the valid depth ends is cut off
                         # (2026-12-05: the real camera's depth ends ~row 342 of 400 and ~25 px in from the sides, unevenly)
MIN_RANGE = 0.10         # m from the camera: nearer depth is the robot's own gripper (sim frames 2026-12-04: the two jaws
                         # sit 0.061-0.073 m from the camera in the bottom corners of every image)


def _groups(xy: np.ndarray, cell: float):
    """Label points by connected cells of a floor grid (8-neighbourhood). Returns (label per point, number of groups)."""
    c = np.floor(xy / cell).astype(np.int64)
    uniq, inv = np.unique(c, axis=0, return_inverse=True)
    index = {(int(a), int(b)): i for i, (a, b) in enumerate(uniq)}
    lab = np.full(len(uniq), -1, int)
    n = 0
    for i0 in range(len(uniq)):
        if lab[i0] >= 0:
            continue
        lab[i0] = n
        stack = [i0]
        while stack:
            a, b = (int(x) for x in uniq[stack.pop()])
            for da in (-1, 0, 1):
                for db in (-1, 0, 1):
                    j = index.get((a + da, b + db))
                    if j is not None and lab[j] < 0:
                        lab[j] = n
                        stack.append(j)
        n += 1
    return lab[np.asarray(inv).ravel()], n


def find_blocks(depth: np.ndarray, K: np.ndarray, T_base_cam: np.ndarray, encoding: str = "32FC1",
                T_out_base: np.ndarray | None = None, out_frame: str = "base_footprint",
                max_range: float = MAX_RANGE):
    """See the module docstring. T_out_base (4x4, out_frame <- base_footprint) adds pos / heading_out_deg in that frame."""
    note = {"floor": "tf", "groups": 0, "rejected": {}}
    d = depth_m(depth, encoding)
    d[(d > max_range) | (d < MIN_RANGE)] = np.nan
    fin = np.isfinite(d)
    v, u = np.nonzero(fin)
    if len(v) == 0:
        return [], note
    Hh, Ww = d.shape                                     # where the valid depth ends, per column and per row (edge flag)
    e_bot = np.where(fin.any(0), Hh - 1 - np.argmax(fin[::-1], 0), -1)
    e_top = np.where(fin.any(0), np.argmax(fin, 0), Hh)
    e_lef = np.where(fin.any(1), np.argmax(fin, 1), Ww)
    e_rig = np.where(fin.any(1), Ww - 1 - np.argmax(fin[:, ::-1], 1), -1)
    z = d[v, u]
    R, t = T_base_cam[:3, :3], T_base_cam[:3, 3]
    pb = np.stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z], 1) @ R.T + t
    plane = floor_plane(pb)
    if plane is not None:
        h, note["floor"] = pb @ plane[0] + plane[1], "fitted"
    else:
        h = pb[:, 2]
    up = h > H_MIN
    p = np.c_[pb[up, :2], h[up]]                         # x, y in the base frame, z = height above the floor
    vu = np.c_[v[up], u[up]]                             # their pixels (edge flag)
    if len(p) == 0:
        return [], note
    lab, n = _groups(p[:, :2], CELL)
    note["groups"] = n
    order = np.argsort(lab, kind="stable")
    cuts = np.cumsum(np.bincount(lab, minlength=n))[:-1]
    blocks = []

    def reject(why):
        note["rejected"][why] = note["rejected"].get(why, 0) + 1

    for q, qv in zip(np.split(p[order], cuts), np.split(vu[order], cuts)):
        if len(q) < MIN_POINTS:
            reject("few_points"); continue
        top = float(np.percentile(q[:, 2], 98))
        if top > H_BLOCK[1]:
            reject("tall"); continue
        if top < H_BLOCK[0]:
            reject("low"); continue
        g = geometry(q)
        if max(g["length"], g["width"]) > SIZE_MAX:
            reject("large"); continue
        if g["support_z"] > 0.0:                         # everything kept here stands on the FLOOR. geometry() takes the
            g["height"], g["support_z"], g["support"] = g["top_z"], 0.0, "floor"   # lowest visible point as the support:
            g["pos_b"][2] = g["top_z"] / 2.0             # from close above only the top face shows, and the centre came
                                                         # out 10 mm too high (sim run 2026-12-04: the grab was too high)
        vv, uu = qv[:, 0], qv[:, 1]
        edge = bool(np.any(vv >= e_bot[uu] - EDGE_PX) or np.any(vv <= e_top[uu] + EDGE_PX) or
                    np.any(uu <= e_lef[vv] + EDGE_PX) or np.any(uu >= e_rig[vv] - EDGE_PX))   # cut off by the view's edge
        g.update(color="block", n_points=int(len(q)), range_m=float(np.hypot(g["pos_b"][0], g["pos_b"][1])), edge=edge)
        if T_out_base is None:
            g.update(pos=list(g["pos_b"]), heading_out_deg=g["heading_deg"], frame="base_footprint")
        else:
            pos = T_out_base[:3, :3] @ np.array(g["pos_b"]) + T_out_base[:3, 3]
            a = np.radians(g["heading_deg"])
            dvec = T_out_base[:3, :3] @ np.array([np.cos(a), np.sin(a), 0.0])
            g.update(pos=[float(x) for x in pos], heading_out_deg=float(np.degrees(np.arctan2(dvec[1], dvec[0])) % 180.0),
                     frame=out_frame)
        blocks.append(g)
    blocks.sort(key=lambda b: b["range_m"])
    return blocks, note
