#!/usr/bin/env python3
"""time_stride.py - how much faster is the vision with every 2nd pixel (clear_lane_v4 VISION_STRIDE = 2)?
Re-runs lane + cube detection on saved frames (lane_frames/*.npz from lane_detect.py --save) at full and half
resolution and prints the times. Offline on the 2026-11-17 real frames (laptop): lane 3-6x faster, cubes within 1 mm.
Nothing moves.   Run next to a lane_frames/ folder:  python3 time_stride.py   (or: python3 time_stride.py <folder>)
"""
import glob
import os
import sys
import time

import numpy as np

from estimate import estimate
from lane_detect import detect_lane

folder = sys.argv[1] if len(sys.argv) > 1 else "lane_frames"
for f in sorted(glob.glob(os.path.join(folder, "*.npz"))):
    z = np.load(f, allow_pickle=True)
    rgb, dep, K, T, enc = z["rgb"], z["depth"], z["K"], z["T"], str(z["encoding"])
    for s in (1, 2):
        r, d, k = rgb[::s, ::s], dep[::s, ::s], K.copy()
        if s > 1:
            k[0, 0] /= s; k[1, 1] /= s
            k[0, 2] = (K[0, 2] + 0.5) / s - 0.5; k[1, 2] = (K[1, 2] + 0.5) / s - 0.5
        t0 = time.time(); L = detect_lane(r, d, k, T, enc); t1 = time.time()
        estimate(r, d, k, T, enc, colors=["red", "green", "blue"]); t2 = time.time()
        print("%-24s stride %d  lane %5.0f ms  cubes %5.0f ms  width %s" % (
            os.path.basename(f), s, 1000 * (t1 - t0), 1000 * (t2 - t1), L.get("lane_width")))
