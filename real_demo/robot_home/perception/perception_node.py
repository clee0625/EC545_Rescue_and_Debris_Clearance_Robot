#!/usr/bin/env python3
"""perception_node.py - ROS 2 "estimate now" service around estimate() (classical RGB-D object estimate).

Service  ~/estimate  (std_srvs/srv/Trigger)  -> one estimate from the latest RGB + depth pair
  response.success   True if at least one coloured object was found (the "ok" flag)
  response.message   JSON:
    {"ok": bool, "reason": str, "frame": "base_link", "stamp": {"sec", "nanosec"}, "image_age_s": float,
     "camera_frame": str, "objects": [ {color, force_class_n, force_onehot, pos [x,y,z] (centre, in frame),
                                        length, width, height, heading_out_deg, heading_ok, shape, shape_conf,
                                        conf_reasons, support, ...diagnostics}, ... nearest first ] }
  stamp = the image stamp the estimate was made from (not the call time).
Why Trigger + JSON (v0): no custom interface package to build on the laptop, the SCC container and the robot. A typed
.srv can replace it once the fields settle.

Topics (same names in Isaac Sim and on the LanderPi; real-robot alignment NOT checked):
  /ascamera/camera_publisher/rgb0/image, /ascamera/camera_publisher/depth0/image_raw, .../depth0/camera_info, /tf
Parameters: base_frame [base_footprint] (floor at z = 0), out_frame [base_link], max_age_s [1.0] (reject older images),
            max_pair_gap_s [0.05] (RGB / depth stamp mismatch), tf_timeout_s [0.2]

Run (WSL, sim playing):   RUST_LOG=off python3 perception_node.py --ros-args -p use_sim_time:=true
Call:                     ros2 service call /perception/estimate std_srvs/srv/Trigger
"""
import json
import os
import sys

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from estimate import estimate  # noqa: E402
from estimate_once import img_to_np, quat_to_T  # noqa: E402

NS = "/ascamera/camera_publisher"


def _sec(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


class Perception(Node):
    def __init__(self):
        super().__init__("perception")
        self.base = self.declare_parameter("base_frame", "base_footprint").value
        self.out = self.declare_parameter("out_frame", "base_link").value
        self.max_age = float(self.declare_parameter("max_age_s", 1.0).value)
        self.max_gap = float(self.declare_parameter("max_pair_gap_s", 0.05).value)
        self.tf_timeout = float(self.declare_parameter("tf_timeout_s", 0.2).value)
        self.rgb = self.depth = self.info = None
        self.create_subscription(Image, NS + "/rgb0/image", lambda m: setattr(self, "rgb", m), 2)
        self.create_subscription(Image, NS + "/depth0/image_raw", lambda m: setattr(self, "depth", m), 2)
        self.create_subscription(CameraInfo, NS + "/depth0/camera_info", lambda m: setattr(self, "info", m), 2)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.create_service(Trigger, "~/estimate", self.on_estimate)
        self.get_logger().info(f"ready: service {self.get_fully_qualified_name()}/estimate | {self.base} -> {self.out}")

    def _fail(self, res, reason, extra=None):
        body = {"ok": False, "reason": reason, "frame": self.out, "objects": []}
        body.update(extra or {})
        res.success, res.message = False, json.dumps(body)
        self.get_logger().warn(f"estimate failed: {reason}")
        return res

    def on_estimate(self, req, res):
        rgb, depth, info = self.rgb, self.depth, self.info              # snapshot (callbacks may replace them)
        if rgb is None or depth is None or info is None:
            return self._fail(res, "no camera data yet", {"have": {"rgb": rgb is not None, "depth": depth is not None,
                                                                    "info": info is not None}})
        gap = abs(_sec(rgb.header.stamp) - _sec(depth.header.stamp))
        if gap > self.max_gap:
            return self._fail(res, f"rgb/depth stamps {gap * 1000:.0f} ms apart (max {self.max_gap * 1000:.0f})")
        age = (self.get_clock().now() - Time.from_msg(depth.header.stamp)).nanoseconds * 1e-9
        if age > self.max_age:
            return self._fail(res, f"image {age:.2f} s old (max {self.max_age})")
        stamp = Time.from_msg(depth.header.stamp)
        try:
            tr = self.tf.lookup_transform(self.base, depth.header.frame_id, stamp, Duration(seconds=self.tf_timeout))
            to = self.tf.lookup_transform(self.out, self.base, stamp, Duration(seconds=self.tf_timeout))
        except Exception as e:  # noqa: BLE001
            return self._fail(res, f"TF at image stamp: {e}")
        T = quat_to_T(tr.transform.translation, tr.transform.rotation)
        T_out = quat_to_T(to.transform.translation, to.transform.rotation)
        try:
            objs = estimate(img_to_np(rgb), img_to_np(depth), np.array(info.k, float).reshape(3, 3), T, depth.encoding,
                            T_out_base=T_out, out_frame=self.out)
        except Exception as e:  # noqa: BLE001
            return self._fail(res, f"estimate() error: {e}")
        objs.sort(key=lambda o: float(np.hypot(o["pos"][0], o["pos"][1])))
        body = {"ok": bool(objs), "reason": "" if objs else "no coloured object found", "frame": self.out,
                "stamp": {"sec": depth.header.stamp.sec, "nanosec": depth.header.stamp.nanosec},
                "image_age_s": round(age, 3), "camera_frame": depth.header.frame_id, "objects": objs}
        res.success, res.message = bool(objs), json.dumps(body)
        self.get_logger().info(f"estimate: {len(objs)} object(s) " +
                               ", ".join(f"{o['color']} {o['shape']} at {np.round(o['pos'], 3).tolist()}" for o in objs))
        return res


def main():
    rclpy.init()
    n = Perception()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
