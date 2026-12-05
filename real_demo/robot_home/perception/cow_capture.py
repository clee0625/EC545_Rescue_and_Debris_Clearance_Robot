#!/usr/bin/env python3
"""cow_capture.py - save camera frames of the rescue target (the black-and-white toy cow) for tuning a cow detector
(EC545 rescue demo, 2026-12-05). It only LISTENS: nothing is commanded, the arm and wheels do not move.

Each run saves N colour + depth frame pairs (npz) and a PNG of each colour frame to cow_frames/<label>_<time>_<k>.*,
with the camera intrinsics and, if TF is up, the camera pose (base_footprint <- camera optical frame).

Run in the container (the arm in whatever pose it is; say which in the label):
    python3 cow_capture.py --label side_lane_0p9m_shade
    python3 cow_capture.py --label sunny_next_to_blocks --n 3
"""
import argparse
import os
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from estimate_once import NS, img_to_np, quat_to_T, to_optical   # noqa: E402


class Grab(Node):
    def __init__(self):
        super().__init__("cow_capture")
        self.rgb = self.depth = self.info = None
        self.create_subscription(Image, NS + "/rgb0/image", lambda m: setattr(self, "rgb", m), 2)
        self.create_subscription(Image, NS + "/depth0/image_raw", lambda m: setattr(self, "depth", m), 2)
        self.create_subscription(CameraInfo, NS + "/depth0/camera_info", lambda m: setattr(self, "info", m), 2)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)


def save_png(path, rgb):
    try:
        import cv2
        cv2.imwrite(path, rgb[..., ::-1])
        return True
    except Exception:  # noqa: BLE001
        try:
            from PIL import Image as PImage
            PImage.fromarray(rgb).save(path)
            return True
        except Exception:  # noqa: BLE001
            return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--label", required=True, help="where the cow is / light / arm pose, e.g. side_lane_0p9m_shade")
    ap.add_argument("--n", type=int, default=2, help="frames to save, 1 s apart")
    ap.add_argument("--out", default="cow_frames")
    a = ap.parse_args()
    rclpy.init()
    n = Grab()
    os.makedirs(a.out, exist_ok=True)
    stamp = time.strftime("%H%M%S")
    for k in range(a.n):
        n.rgb = n.depth = None
        t0 = time.time()
        while time.time() - t0 < 10.0 and (n.rgb is None or n.depth is None or n.info is None):
            rclpy.spin_once(n, timeout_sec=0.1)
        if n.rgb is None or n.depth is None or n.info is None:
            have = dict(rgb=n.rgb is not None, depth=n.depth is not None, info=n.info is not None)
            sys.exit("[COW] no complete frame within 10 s: %s - is the camera running?" % have)
        T = T_out = None
        try:
            tr = n.tf.lookup_transform("base_footprint", n.depth.header.frame_id, Time())
            T, conv = to_optical(quat_to_T(tr.transform.translation, tr.transform.rotation), "auto")
            to = n.tf.lookup_transform("base_link", "base_footprint", Time())
            T_out = quat_to_T(to.transform.translation, to.transform.rotation)
        except Exception as e:  # noqa: BLE001
            conv = "no TF (%s)" % type(e).__name__
        rgb, depth = img_to_np(n.rgb), img_to_np(n.depth)
        base = os.path.join(a.out, "%s_%s_%d" % (a.label, stamp, k))
        np.savez_compressed(base + ".npz", rgb=rgb, depth=depth, K=np.array(n.info.k, float).reshape(3, 3),
                            T=T if T is not None else np.zeros((0,)), T_out=T_out if T_out is not None else np.zeros((0,)),
                            depth_encoding=n.depth.encoding, rgb_encoding=n.rgb.encoding, label=a.label)
        png = save_png(base + ".png", rgb)
        print("[COW] saved %s.npz%s | rgb %s %s | depth %s %s | camera pose: %s" % (
            base, " + .png" if png else " (no PNG writer)", n.rgb.encoding, rgb.shape, n.depth.encoding, depth.shape, conv), flush=True)
        if k + 1 < a.n:
            time.sleep(1.0)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
