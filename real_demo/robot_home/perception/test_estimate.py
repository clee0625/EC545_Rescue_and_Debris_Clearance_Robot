#!/usr/bin/env python3
"""test_estimate.py - synthetic ray-cast test for estimate(): known shapes on the floor, rendered from a given camera pose.

    python3 test_estimate.py            # all shapes from the sim LOOK pose and a downward pose
Prints estimate vs truth. Synthetic depth is perfect (no noise, no edge effects), so passing here is necessary, not
sufficient: still check on Isaac Sim frames (estimate_once.py) and on the real camera.
"""
import numpy as np

from estimate import estimate

H, W = 400, 640
K = np.array([[448.62, 0, 320.0], [0, 448.62, 200.0], [0, 0, 1]])
# camera poses (base_footprint <- optical): LOOK pose from the sim TF (2026-11-08), and a 60-deg-down pose (made up)
T_LOOK = np.array([[-0.001, -0.259, 0.966, 0.181], [-1.0, 0.0, -0.001, 0.0], [0.0, -0.966, -0.259, 0.296], [0, 0, 0, 1]])


def pitch_pose(x, z, pitch_deg):
    p = np.radians(pitch_deg)                       # downward pitch of the optical axis
    fwd = np.array([np.cos(p), 0, -np.sin(p)])
    right = np.array([0, -1.0, 0])
    down = np.cross(fwd, right)
    T = np.eye(4)
    T[:3, :3] = np.stack([right, down, fwd], 1)
    T[:3, 3] = [x, 0, z]
    return T


T_DOWN = pitch_pose(0.10, 0.30, 60)
COL = {"red": (220, 20, 20), "yellow": (230, 210, 20), "green": (20, 180, 40), "blue": (20, 40, 220)}


def rays(T):
    v, u = np.mgrid[0:H, 0:W]
    dc = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones((H, W))], -1)   # optical, z = 1
    return T[:3, 3], dc @ T[:3, :3].T                                                           # depth = ray parameter


def hit_box(o, d, c, size, yaw):
    R = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
    ol, dl = R.T @ (o - c), d @ R
    h = np.array(size) / 2
    with np.errstate(divide="ignore", invalid="ignore"):
        t1, t2 = (-h - ol) / dl, (h - ol) / dl
    tn, tf = np.minimum(t1, t2).max(-1), np.maximum(t1, t2).min(-1)
    return np.where((tn <= tf) & (tn > 0), tn, np.inf)


def hit_cyl(o, d, c, r, L, axis):
    """Cylinder radius r, length L, centre c, axis unit vector (3,). Side + caps."""
    a = np.asarray(axis, float)
    oc = o - c
    dp = d - (d @ a)[..., None] * a
    op = oc - (oc @ a) * a
    A, B, C = (dp * dp).sum(-1), 2 * (dp @ op), op @ op - r * r
    disc = B * B - 4 * A * C
    with np.errstate(invalid="ignore", divide="ignore"):
        t = (-B - np.sqrt(disc)) / (2 * A)
    s = oc @ a + t * (d @ a)
    side = np.where((disc >= 0) & (t > 0) & (np.abs(s) <= L / 2), t, np.inf)
    best = side
    for sgn in (-1, 1):
        cap = c + sgn * a * L / 2
        with np.errstate(divide="ignore", invalid="ignore"):
            tc = ((cap - o) @ a) / (d @ a)
        p = o + tc[..., None] * d
        ok = (tc > 0) & (np.linalg.norm(p - cap, axis=-1) <= r)
        best = np.minimum(best, np.where(ok, tc, np.inf))
    return best


def hit_sphere(o, d, c, r):
    oc = o - c
    A, B, C = (d * d).sum(-1), 2 * (d @ oc), oc @ oc - r * r
    disc = B * B - 4 * A * C
    with np.errstate(invalid="ignore"):
        t = (-B - np.sqrt(disc)) / (2 * A)
    return np.where((disc >= 0) & (t > 0), t, np.inf)


def render(T, obj_t, color, extra=()):
    """extra: (t, rgb) of uncoloured items (e.g. a grey table) drawn together with the object."""
    o, d = rays(T)
    with np.errstate(divide="ignore", invalid="ignore"):
        tf = np.where(d[..., 2] < 0, -o[2] / d[..., 2], np.inf)              # floor z = 0
    depth = np.minimum(tf, obj_t)
    rgb = np.full((H, W, 3), 60, np.uint8)
    for te, ce in extra:
        hit = te < depth
        depth = np.where(hit, te, depth)
        rgb[hit] = ce
    rgb[obj_t <= depth] = COL[color]
    depth[~np.isfinite(depth)] = 0
    return rgb, depth.astype(np.float32)


def case(name, T, color, t_obj, truth, extra=()):
    rgb, depth = render(T, t_obj, color, extra)
    est = [e for e in estimate(rgb, depth, K, T) if e["color"] == color]
    if not est:
        print(f"{name:28s} NOT FOUND | truth {truth}")
        return
    e = est[0]
    p = e["pos_b"]
    print(f"{name:28s} shape {e['shape']:14s}({e['shape_conf']}) pos {np.round(p, 3).tolist()} "
          f"L {e['length']:.3f} W {e['width']:.3f} H {e['height']:.3f} yaw {e['heading_deg']:5.1f}"
          f"{'' if e['heading_ok'] else '(n/a)'} sup {e['support']} | truth {truth}")


if __name__ == "__main__":
    for pose, T, x in (("LOOK", T_LOOK, 0.70), ("DOWN60", T_DOWN, 0.30)):
        o, d = rays(T)
        c = np.array([x, 0.02, 0.015])
        case(f"{pose} cube 30", T, "blue", hit_box(o, d, c, (0.03, 0.03, 0.03), np.radians(20)),
             f"cuboid ({x}, 0.02, 0.015) 30x30x30 yaw 20 (n/a)")
        c = np.array([x, -0.02, 0.0125])
        case(f"{pose} box 60x30x25 yaw 30", T, "green", hit_box(o, d, c, (0.06, 0.03, 0.025), np.radians(30)),
             f"cuboid ({x}, -0.02, 0.0125) L 0.06 W 0.03 H 0.025 yaw 30")
        c = np.array([x, 0.0, 0.02])
        case(f"{pose} cylinder d30 h40", T, "yellow", hit_cyl(o, d, c, 0.015, 0.04, (0, 0, 1)),
             f"cylinder ({x}, 0, 0.02) d 0.03 H 0.04")
        c = np.array([x, 0.0, 0.0125])
        ax = (np.cos(np.radians(120)), np.sin(np.radians(120)), 0)
        case(f"{pose} lying cyl d25 L100 yaw120", T, "red", hit_cyl(o, d, c, 0.0125, 0.10, ax),
             f"cylinder_lying ({x}, 0, 0.0125) L 0.10 W 0.025 yaw 120")
        c = np.array([x, 0.0, 0.02])
        case(f"{pose} sphere d40", T, "blue", hit_sphere(o, d, c, 0.02), f"sphere ({x}, 0, 0.02) d 0.04")

    # object on a 10 cm table (25 x 25 cm, grey), cube 30 mm: straight down (support from the ring) and 60 deg down
    print("--- table 25x25x10 cm, cube 30 mm on top (centre z truth 0.115)")
    for pose, T, tx, cx in (("DOWN90 table centre", pitch_pose(0.30, 0.40, 90), 0.30, 0.30),
                            ("DOWN90 near edge", pitch_pose(0.20, 0.40, 90), 0.30, 0.30 - 0.125 + 0.0225),
                            ("DOWN60 near edge", T_DOWN, 0.42, 0.42 - 0.125 + 0.0225),
                            ("LOOK near edge", T_LOOK, 0.80, 0.80 - 0.125 + 0.0225)):
        o, d = rays(T)
        table = hit_box(o, d, np.array([tx, 0.0, 0.05]), (0.25, 0.25, 0.10), 0.0)
        cube = hit_box(o, d, np.array([cx, 0.0, 0.115]), (0.03, 0.03, 0.03), 0.0)
        case(pose, T, "blue", cube, f"cuboid ({cx:.4f}, 0, 0.115) on table top 0.10", extra=((table, (150, 150, 150)),))
