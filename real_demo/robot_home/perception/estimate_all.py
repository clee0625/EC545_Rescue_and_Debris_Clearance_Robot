#!/usr/bin/env python3
"""estimate_all.py - EVERY object of each colour in one frame (estimate.py keeps only the LARGEST blob per colour).

    estimate_all(rgb, depth, K, T_base_cam, encoding, colors, T_out_base, out_frame) -> list of dicts, same keys as
    estimate.estimate() (color, pos, pos_b, heading_out_deg, shape, ...), one per object, plus at_border (object cut by
    the image edge: its centre is biased).

Why (2026-11-19): in the dense debris band (build_arena.py, 50-65 cubes) clear_lane_v3's survey mapped only 10 of 64
cubes, because estimate() returns at most one cube per colour per frame. estimate.py is left untouched (EC601 uses it).

How: same steps as estimate() (colour mask, depth range, floor plane, points above the floor), but the colour's points
are split into objects in FLOOR space (x-y grid of CELL m, 8-connected cells = one object) instead of picking the
largest image blob. Splitting on the floor separates two same-colour cubes that touch in the image (one behind the
other) and keeps the faces of one cube together. Each object then goes through estimate.geometry() as before.
Cubes closer than ~2 CELL (3 cm gap) merge into one object: build_arena.py keeps cube centres >= 7 cm apart (4 cm gap).
"""
from __future__ import annotations

import numpy as np

from estimate import (COLORS, FLOOR_MIN, MAX_RANGE, MIN_POINTS, RING_OUT, back_project, color_mask, depth_m,
                      floor_plane, force_onehot, geometry, ring_mask, rgb_to_hsv)

BORDER = 2            # px, object pixels this close to the image edge -> at_border True
CELL = 0.010          # m, floor grid for splitting a colour's points into objects (choice; 30 mm cubes, gap >= 4 cm;
                      # synthetic test 2026-11-19: 0.015 merged two near cubes, 0.010 none, centre error <= 7 mm)


def cluster_xy(xy: np.ndarray, cell: float = CELL) -> np.ndarray:
    """label per point: points whose grid cells touch (8-neighbours) share a label 0..n-1 (pure python, no scipy)."""
    ij = np.floor(xy / cell).astype(np.int64)
    cells = {}
    for k, key in enumerate(map(tuple, ij)):
        cells.setdefault(key, []).append(k)
    lab_cell, n = {}, 0
    for start in cells:
        if start in lab_cell:
            continue
        lab_cell[start] = n
        stack = [start]
        while stack:
            ci, cj = stack.pop()
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    nb = (ci + di, cj + dj)
                    if nb in cells and nb not in lab_cell:
                        lab_cell[nb] = n
                        stack.append(nb)
        n += 1
    labels = np.empty(len(xy), np.int64)
    for key, idx in cells.items():
        labels[idx] = lab_cell[key]
    return labels


def estimate_all(rgb: np.ndarray, depth: np.ndarray, K: np.ndarray, T_base_cam: np.ndarray, encoding: str = "32FC1",
                 colors=None, T_out_base: np.ndarray | None = None, out_frame: str = "base_footprint",
                 cell: float = CELL, min_points: int = MIN_POINTS) -> list[dict]:
    d = depth_m(depth, encoding)
    d[d > MAX_RANGE] = np.nan
    hsv = rgb_to_hsv(rgb)
    R, t = T_base_cam[:3, :3], T_base_cam[:3, 3]
    plane = floor_plane(back_project(np.ones(d.shape, bool), d, K) @ R.T + t)
    H, W = d.shape
    found = []
    for name in colors or COLORS:
        cm = color_mask(hsv, name)
        m = cm & np.isfinite(d)
        if m.sum() < min_points:
            continue
        v, u = np.nonzero(m)
        z = d[v, u]
        p = np.stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z], 1) @ R.T + t
        if plane is not None:
            p[:, 2] = p @ plane[0] + plane[1]           # z := height above the fitted floor
        keep = p[:, 2] > FLOOR_MIN                      # drops same-coloured floor (tape)
        v, u, p = v[keep], u[keep], p[keep]
        if len(p) < min_points:
            continue
        labels = cluster_xy(p[:, :2], cell)
        for k in range(int(labels.max()) + 1):
            sel = labels == k
            if sel.sum() < min_points:
                continue
            pb = p[sel]
            vs, us = v[sel], u[sel]
            # ring around this object only, computed in a crop (fast)
            r0, r1 = max(0, vs.min() - RING_OUT - 1), min(H, vs.max() + RING_OUT + 2)
            c0, c1 = max(0, us.min() - RING_OUT - 1), min(W, us.max() + RING_OUT + 2)
            mk = np.zeros((r1 - r0, c1 - c0), bool)
            mk[vs - r0, us - c0] = True
            dc = d[r0:r1, c0:c1]
            ring = ring_mask(mk) & np.isfinite(dc) & ~cm[r0:r1, c0:c1]
            ring_h = None
            if ring.any():
                Kc = K.copy()
                Kc[0, 2] -= c0
                Kc[1, 2] -= r0
                rb = back_project(ring, dc, Kc) @ R.T + t
                ring_h = rb @ plane[0] + plane[1] if plane is not None else rb[:, 2]
            g = geometry(pb, ring_h)
            g.update(color=name, force_class_n=COLORS[name][0], force_onehot=force_onehot(name), n_points=int(len(pb)))
            # cut by the image edge -> its centre is biased; a survey can skip it (another look sees it whole)
            g["at_border"] = bool(vs.min() <= BORDER or us.min() <= BORDER or vs.max() >= H - 1 - BORDER or
                                  us.max() >= W - 1 - BORDER)
            if T_out_base is None:
                g.update(pos=list(g["pos_b"]), heading_out_deg=g["heading_deg"], frame="base_footprint")
            else:
                pos = T_out_base[:3, :3] @ np.array(g["pos_b"]) + T_out_base[:3, 3]
                h = np.radians(g["heading_deg"])
                dvec = T_out_base[:3, :3] @ np.array([np.cos(h), np.sin(h), 0.0])
                g.update(pos=[float(x) for x in pos],
                         heading_out_deg=float(np.degrees(np.arctan2(dvec[1], dvec[0])) % 180.0), frame=out_frame)
            found.append(g)
    return found
