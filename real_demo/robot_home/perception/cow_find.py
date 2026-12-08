#!/usr/bin/env python3
"""cow_find.py - the rescue target (black-and-white toy cow) from one colour + depth frame (v0, 2026-12-05; EC545 demo).

    find_cow(rgb, depth, K, T_base_cam, encoding="mono16", T_out_base=None, max_range=1.5) -> (cow or None, note)
        cow   dict: pos_b (x, y, z centre in base_footprint, m), range_m, bearing_deg (left +), length, width, height,
              white, black, n_points, uv (pixel centre) and, with T_out_base, pos in that frame (e.g. odom)
        note  floor ('fitted' | 'tf'), candidates [one line per rejected group]

Same pipeline as block_find.py (points above the fitted floor, grouped on a floor grid), then two tests per group:
    shape  top H_COW[0]..H_COW[1] above the floor, footprint long side LEN_COW[0]..LEN_COW[1]
           (every demo block is <= 42 mm tall lying down; the cow measured 50-80 mm)
    colour WHITE_MIN of the group's pixels white (V > 150, S < 60); the floor is not in the group, only what stands up
The best group (most points) wins.

Tuned on 18 real frames (cow_frames_1205: white tile floor, shade, cow 0.15-0.21 m past the camera foot, standing,
facing, side-on and lying). Measured there: top 0.050-0.080 m, long side 0.05-0.11 m, white 0.24-0.71.
Things also in those frames and rejected: two blocks (top 0.030 m), people's shoes (white <= 0.08).
Not tested: the demo carpet, other light, the cow farther than 0.25 m, white shoes or socks in view.
Its black patches return no depth on this camera (holes), so black is reported but not tested.

Offline check on saved frames (no TF in them: the camera pose is taken from the floor seen in the frame):
    python3 cow_find.py cow_frames/*.npz
"""
from __future__ import annotations

import sys

import numpy as np

from block_find import _groups
from estimate import depth_m, floor_plane, rgb_to_hsv

H_MIN = 0.015            # m above the floor: lower points are floor
H_COW = (0.045, 0.15)    # m: accepted top of the cow (real frames: 0.050 lying - 0.080 standing)
LEN_COW = (0.04, 0.22)   # m: accepted footprint long side (real frames: 0.05 facing the camera - 0.11 side-on)
WHITE_MIN = 0.15         # fraction of the group's pixels that are white (real frames: >= 0.24; shoes <= 0.08)
CELL = 0.015             # m: grid for grouping; coarser than block_find so the cow's depth holes do not split it
MIN_POINTS = 150
MIN_RANGE, MAX_RANGE = 0.10, 1.5   # m from the camera, as in block_find.py


def find_cow(rgb, depth, K, T_base_cam, encoding="mono16", T_out_base=None, max_range=MAX_RANGE):
    note = {"floor": "tf", "candidates": []}
    d = depth_m(depth, encoding)
    d[(d > max_range) | (d < MIN_RANGE)] = np.nan
    v, u = np.nonzero(np.isfinite(d))
    if len(v) == 0:
        return None, note
    z = d[v, u]
    R, t = T_base_cam[:3, :3], T_base_cam[:3, 3]
    pb = np.stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z], 1) @ R.T + t
    plane = floor_plane(pb)
    if plane is not None:
        h, note["floor"] = pb @ plane[0] + plane[1], "fitted"
    else:
        h = pb[:, 2]
    up = h > H_MIN
    if not up.any():
        return None, note
    p, h, u, v = pb[up], h[up], u[up], v[up]
    lab, n = _groups(p[:, :2], CELL)
    hsv = rgb_to_hsv(rgb)
    white_px = (hsv[..., 2] > 150) & (hsv[..., 1] < 60)
    black_px = hsv[..., 2] < 60
    best = None
    for i in range(n):
        s = lab == i
        if s.sum() < MIN_POINTS:
            continue
        q = p[s, :2]
        top = float(np.percentile(h[s], 95))
        c = q.mean(0)
        w, vec = np.linalg.eigh(np.cov((q - c).T))
        proj = (q - c) @ vec                                   # footprint along its two main axes
        L, W = sorted(np.percentile(proj, 98, 0) - np.percentile(proj, 2, 0), reverse=True)
        uu, vv = u[s], v[s]
        white = float(white_px[vv, uu].mean())
        box = black_px[vv.min():vv.max() + 1, uu.min():uu.max() + 1]   # black patches are depth holes: use the box
        black = float(box.mean())
        ax_l = vec[:, int(np.argmax(w))]                       # (v12 r7, extra key) the long axis' direction
        g = dict(pos_b=[float(c[0]), float(c[1]), top / 2.0], range_m=float(np.hypot(*c)),
                 heading_deg=float(np.degrees(np.arctan2(ax_l[1], ax_l[0]))),
                 bearing_deg=float(np.degrees(np.arctan2(c[1], c[0]))), length=float(L), width=float(W),
                 height=top, white=white, black=black, n_points=int(s.sum()),
                 uv=[int(np.median(uu)), int(np.median(vv))])
        why = []
        if not H_COW[0] <= top <= H_COW[1]:
            why.append("top %.3f" % top)
        if not LEN_COW[0] <= L <= LEN_COW[1]:
            why.append("long side %.3f" % L)
        if white < WHITE_MIN:
            why.append("white %.2f" % white)
        if why:
            note["candidates"].append("at (%.2f, %.2f): %s" % (c[0], c[1], ", ".join(why)))
            continue
        if best is None or g["n_points"] > best["n_points"]:
            best = g
    if best is not None and T_out_base is not None:
        best["pos"] = [float(x) for x in T_out_base[:3, :3] @ np.array(best["pos_b"]) + T_out_base[:3, 3]]
    return best, note


def pose_from_floor(depth, K, encoding="mono16", seed=0):
    """Offline only (frames saved without TF): base_footprint <- camera from the floor seen in the frame.
    Origin = the floor point below the camera, x = the camera's view direction along the floor, z = up.
    The real base_footprint origin is elsewhere on the robot, so positions from this are relative to the camera foot."""
    d = depth_m(depth, encoding)
    v, u = np.nonzero(np.isfinite(d) & (d > MIN_RANGE) & (d < MAX_RANGE))
    z = d[v, u]
    P = np.stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z], 1)
    rng = np.random.default_rng(seed)
    sub = P[rng.choice(len(P), min(len(P), 5000), replace=False)]
    best, best_k = None, 0
    for _ in range(200):
        a, b, e = sub[rng.choice(len(sub), 3, replace=False)]
        nrm = np.cross(b - a, e - a)
        if np.linalg.norm(nrm) < 1e-9:
            continue
        nrm /= np.linalg.norm(nrm)
        k = int((np.abs((sub - a) @ nrm) < 0.008).sum())
        if k > best_k:
            best, best_k = (nrm, -nrm @ a), k
    nrm, c = best
    if c < 0:
        nrm, c = -nrm, -c                                      # up = towards the camera
    x = np.array([0.0, 0.0, 1.0]) - nrm[2] * nrm
    x /= np.linalg.norm(x)
    R = np.stack([x, np.cross(nrm, x), nrm])                   # rows: base axes in camera coordinates
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = [0.0, 0.0, c]
    return T


if __name__ == "__main__":
    for f in sys.argv[1:]:
        dat = np.load(f, allow_pickle=True)
        T = dat["T"] if dat["T"].size else pose_from_floor(dat["depth"], dat["K"], str(dat["depth_encoding"]))
        cow, nt = find_cow(dat["rgb"], dat["depth"], dat["K"], T, str(dat["depth_encoding"]))
        name = f.rsplit("/", 1)[-1]
        if cow:
            print("%s COW at (%.2f, %.2f) m, bearing %+.0f deg | top %.3f long %.3f wide %.3f | white %.2f black %.2f | px %s"
                  % (name, *cow["pos_b"][:2], cow["bearing_deg"], cow["height"], cow["length"], cow["width"],
                     cow["white"], cow["black"], cow["uv"]))
        else:
            print("%s no cow" % name)
        for line in nt["candidates"]:
            print("      rejected", line)
