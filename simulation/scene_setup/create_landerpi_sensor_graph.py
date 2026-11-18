# create_landerpi_sensor_graph.py - ROS 2 Action Graph for the LanderPi SENSORS (Isaac Sim 6.1, Script Editor)
#
# Separate graph /LanderPi_Sensors (the drive/arm graph /LanderPi_ROS2 is not touched).
# Topics and frames copied from Hiwonder's real drivers so the same ROS 2 code runs on sim and robot.
# Run with the simulation STOPPED. Safe to re-run: only missing nodes/sections are added.
#
#   IMU    : Imu_Sensor under imu_link  -> /ros_robot_controller/imu_raw (sensor_msgs/Imu), frame imu_link
#            (Hiwonder ros_robot_controller_node.py: '~/imu_raw', imu_frame 'imu_link'; QMI8658 on the controller)
#            readGravity = True: a real accelerometer measures gravity; Hiwonder's imu_calib + complementary
#            filter run on this raw data.
# Node types / attribute names from the Isaac Sim 6.1 node reference pages
# (OgnIsaacReadIMU, OgnROS2PublishImu, OgnIsaacReadSimulationTime, OgnROS2Context).

import omni.graph.core as og
import omni.usd
from pxr import Sdf

GRAPH = "/LanderPi_Sensors"
IMU_TOPIC, IMU_FRAME = "ros_robot_controller/imu_raw", "imu_link"

stage = omni.usd.get_context().get_stage()
imu = next((p for p in stage.Traverse() if p.GetName() == "Imu_Sensor"
            and p.GetParent().GetName() == "imu_link"), None)
assert imu is not None, "Imu_Sensor under imu_link not found - create it first (right-click the OUTER imu_link)"
print("IMU sensor:", imu.GetPath())

keys = og.Controller.Keys
graph_exists = stage.GetPrimAtPath(GRAPH).IsValid()
if not graph_exists:
    og.Controller.edit({"graph_path": GRAPH, "evaluator_name": "execution"}, {
        keys.CREATE_NODES: [
            ("Tick", "omni.graph.action.OnPlaybackTick"),
            ("Context", "isaacsim.ros2.bridge.ROS2Context"),
            ("SimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
        ],
        keys.SET_VALUES: [("SimTime.inputs:resetOnStop", True)],
    })
    print("created graph", GRAPH)

G = lambda s: GRAPH + "/" + s          # full paths: editing an existing graph does not resolve short names


def connected(dst):
    a = og.Controller.attribute(G(dst))
    return a is not None and len(a.get_upstream_connections()) > 0


if stage.GetPrimAtPath(G("ReadIMU")).IsValid() and connected("ReadIMU.inputs:execIn"):
    print("IMU section already exists - nothing added")
else:
    old = [n for n in ("ReadIMU", "PubIMU") if stage.GetPrimAtPath(G(n)).IsValid()]
    if old:                                     # half-built section from an earlier failed run (only our nodes)
        og.Controller.edit(GRAPH, {keys.DELETE_NODES: old})
        print("removed half-built IMU nodes:", old)
    og.Controller.edit(GRAPH, {
        keys.CREATE_NODES: [
            ("ReadIMU", "isaacsim.sensors.physics.IsaacReadIMU"),
            ("PubIMU", "isaacsim.ros2.bridge.ROS2PublishImu"),
        ],
        keys.SET_VALUES: [
            ("ReadIMU.inputs:imuPrim", [Sdf.Path(str(imu.GetPath()))]),
            ("ReadIMU.inputs:readGravity", True),
            ("PubIMU.inputs:topicName", IMU_TOPIC),
            ("PubIMU.inputs:frameId", IMU_FRAME),
        ],
    })
    og.Controller.edit(GRAPH, {
        keys.CONNECT: [
            (G("Tick.outputs:tick"), G("ReadIMU.inputs:execIn")),
            (G("ReadIMU.outputs:execOut"), G("PubIMU.inputs:execIn")),
            (G("Context.outputs:context"), G("PubIMU.inputs:context")),
            (G("SimTime.outputs:simulationTime"), G("PubIMU.inputs:timeStamp")),
            (G("ReadIMU.outputs:linAcc"), G("PubIMU.inputs:linearAcceleration")),
            (G("ReadIMU.outputs:angVel"), G("PubIMU.inputs:angularVelocity")),
            (G("ReadIMU.outputs:orientation"), G("PubIMU.inputs:orientation")),
        ],
    })
    print("added IMU section -> /%s (frame %s)" % (IMU_TOPIC, IMU_FRAME))

# ---------------- Depth camera (Aurora930 on the wrist) ----------------
# Specs: LanderPi user manual (Hiwonder wiki) - depth 640x400, FOV H71 x V46 deg, 5-15 fps.
# Topics: Hiwonder peripherals/launch/include/aurora930.launch.py remappings. Frame: depth_camera_link
# (Hiwonder's static tf depth_cam_link -> depth_camera_link, the optical frame; exact frame_id the driver stamps
# is not verified). The IR stream (ir0/image) is not simulated.
CAMERA = True
CAM_W, CAM_H, HFOV_DEG = 640, 400, 71.0
CAM_FRAME = "depth_camera_link"
CAM_TOPICS = {"rgb": "ascamera/camera_publisher/rgb0/image",
              "rgb_info": "ascamera/camera_publisher/rgb0/camera_info",
              "depth": "ascamera/camera_publisher/depth0/image_raw",
              "depth_info": "ascamera/camera_publisher/depth0/camera_info",
              "points": "ascamera/camera_publisher/depth0/points"}

if CAMERA:
    import math
    from pxr import Gf, UsdGeom
    link = next((p for p in stage.Traverse() if p.GetName() == "depth_cam_link"
                 and p.GetParent().GetName() == "camera_connect_link"), None)
    assert link is not None, "depth_cam_link not found"
    cam_path = link.GetPath().AppendChild("Aurora930_Camera")
    if not stage.GetPrimAtPath(cam_path).IsValid():
        cam = UsdGeom.Camera.Define(stage, cam_path)
        F = 1.8
        cam.CreateFocalLengthAttr(F)
        cam.CreateHorizontalApertureAttr(2 * F * math.tan(math.radians(HFOV_DEG / 2)))
        cam.CreateVerticalApertureAttr(2 * F * math.tan(math.radians(HFOV_DEG / 2)) * CAM_H / CAM_W)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 100.0))
        # USD cameras look along -Z with +Y up; the URDF link looks along +X with +Z up (REP-103).
        # Rows = camera axes expressed in the link frame: x_cam = -Y, y_cam = +Z, z_cam = -X.
        UsdGeom.Xformable(cam).AddTransformOp().Set(Gf.Matrix4d(0, -1, 0, 0,
                                                                0, 0, 1, 0,
                                                                -1, 0, 0, 0,
                                                                0, 0, 0, 1))
        print("created camera", cam_path)
    else:
        print("camera exists:", cam_path)

    if stage.GetPrimAtPath(G("CamRP")).IsValid() and connected("CamRP.inputs:execIn"):
        print("camera section already exists - nothing added")
    else:
        names = ["CamRP", "CamRGB", "CamRGBInfo", "CamDepth", "CamDepthInfo", "CamPoints"]
        old = [n for n in names if stage.GetPrimAtPath(G(n)).IsValid()]
        if old:
            og.Controller.edit(GRAPH, {keys.DELETE_NODES: old})
            print("removed half-built camera nodes:", old)
        helper, info = "isaacsim.ros2.bridge.ROS2CameraHelper", "isaacsim.ros2.bridge.ROS2CameraInfoHelper"
        og.Controller.edit(GRAPH, {
            keys.CREATE_NODES: [("CamRP", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
                                ("CamRGB", helper), ("CamRGBInfo", info),
                                ("CamDepth", helper), ("CamDepthInfo", info), ("CamPoints", helper)],
            keys.SET_VALUES: [
                ("CamRP.inputs:cameraPrim", [Sdf.Path(str(cam_path))]),
                ("CamRP.inputs:width", CAM_W), ("CamRP.inputs:height", CAM_H),
                ("CamRGB.inputs:type", "rgb"), ("CamRGB.inputs:topicName", CAM_TOPICS["rgb"]),
                ("CamRGBInfo.inputs:topicName", CAM_TOPICS["rgb_info"]),
                ("CamDepth.inputs:type", "depth"), ("CamDepth.inputs:topicName", CAM_TOPICS["depth"]),
                ("CamDepthInfo.inputs:topicName", CAM_TOPICS["depth_info"]),
                ("CamPoints.inputs:type", "depth_pcl"), ("CamPoints.inputs:topicName", CAM_TOPICS["points"]),
            ] + [("%s.inputs:frameId" % n, CAM_FRAME) for n in names[1:]],
        })
        conns = [(G("Tick.outputs:tick"), G("CamRP.inputs:execIn"))]
        for n in names[1:]:
            conns += [(G("CamRP.outputs:execOut"), G(n + ".inputs:execIn")),
                      (G("CamRP.outputs:renderProductPath"), G(n + ".inputs:renderProductPath")),
                      (G("Context.outputs:context"), G(n + ".inputs:context"))]
        og.Controller.edit(GRAPH, {keys.CONNECT: conns})
        print("added camera section (%dx%d, HFOV %.0f deg) -> /%s ... (frame %s)" % (
            CAM_W, CAM_H, HFOV_DEG, CAM_TOPICS["rgb"], CAM_FRAME))

# ---------------- Lidar (MS200, RTX) ----------------
# Specs: LanderPi user manual (Hiwonder wiki) - 360 deg, 0.8 deg resolution, 0.1 m min, 13.4 m radius,
# 4500 measurements/s, 7-15 Hz. Topic/frame: Hiwonder lidar.launch.py -> raw scan on 'scan_raw', frame 'lidar_frame'
# (Hiwonder's laser filter then makes /scan; run that filter in WSL with their config to get /scan).
# Started from NVIDIA's Example_Rotary_2D profile; only these attributes are changed (0.8 deg = 360*10/4500).
# Tested 2026-10-29: farRangeM = 13.4 (also with minReflectionRangeM = 13.4) -> NO scans are published at all,
# so the profile keeps 200 m and the MS200's 13.4 m hardware limit is imitated in ROS with a sim-only
# laser_filters LaserScanRangeFilter. nearRangeM 0.1 and patternFiringRateHz 4500 (-> 0.8 deg) work.
LIDAR = True
# Isaac publishes the unlimited scan here; sim_lidar_range.yaml (laser_filters) cuts it to 13.4 m -> /scan_raw,
# then Hiwonder's own filter makes /scan exactly as on the real robot.
LIDAR_TOPIC, LIDAR_FRAME = "isaac/scan_full", "lidar_frame"
LIDAR_SET = {"omni:sensor:Core:nearRangeM": 0.1,
             "omni:sensor:Core:farRangeM": 200.0,            # profile default - 13.4 stops all output (see above)
             "omni:sensor:Core:minReflectionRangeM": 200.0,  # profile default
             "omni:sensor:Core:scanRateBaseHz": 10,         # NVIDIA tutorial: tick rate must match this
             "omni:sensor:Core:patternFiringRateHz": 4500}   # -> 360 * 10 / 4500 = 0.8 deg

if LIDAR:
    lf = next(p for p in stage.Traverse() if p.GetName() == "lidar_frame"
              and p.GetParent().GetName() == "back_shell_middle_link")
    lidar = next((c for c in lf.GetChildren() if c.GetTypeName() == "OmniLidar"), None)
    assert lidar is not None, "no RTX lidar (OmniLidar) under lidar_frame - create Example Rotary 2D there first"
    for k, v in LIDAR_SET.items():
        a = lidar.GetAttribute(k)
        old_v = a.Get() if a else None
        if a:
            a.Set(type(old_v)(v) if old_v is not None else v)
        print("   %-42s %s -> %s" % (k, old_v, lidar.GetAttribute(k).Get() if a else "ATTRIBUTE MISSING"))

    if stage.GetPrimAtPath(G("LidarRP")).IsValid() and connected("LidarRP.inputs:execIn"):
        # write the USD attribute itself (og attribute .set() did not persist to the file - found 2026-10-29)
        stage.GetPrimAtPath(G("LidarScan")).GetAttribute("inputs:topicName").Set(LIDAR_TOPIC)
        print("lidar section already exists - topic set to /%s" % LIDAR_TOPIC)
    else:
        old = [n for n in ("LidarRP", "LidarScan") if stage.GetPrimAtPath(G(n)).IsValid()]
        if old:
            og.Controller.edit(GRAPH, {keys.DELETE_NODES: old})
            print("removed half-built lidar nodes:", old)
        og.Controller.edit(GRAPH, {
            keys.CREATE_NODES: [("LidarRP", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
                                ("LidarScan", "isaacsim.ros2.bridge.ROS2RtxLidarHelper")],
            keys.SET_VALUES: [("LidarRP.inputs:cameraPrim", [Sdf.Path(str(lidar.GetPath()))]),
                              ("LidarScan.inputs:type", "laser_scan"),
                              ("LidarScan.inputs:topicName", LIDAR_TOPIC),
                              ("LidarScan.inputs:frameId", LIDAR_FRAME),
                              ("LidarScan.inputs:fullScan", True)],
        })
        og.Controller.edit(GRAPH, {keys.CONNECT: [
            (G("Tick.outputs:tick"), G("LidarRP.inputs:execIn")),
            (G("LidarRP.outputs:execOut"), G("LidarScan.inputs:execIn")),
            (G("LidarRP.outputs:renderProductPath"), G("LidarScan.inputs:renderProductPath")),
            (G("Context.outputs:context"), G("LidarScan.inputs:context")),
        ]})
        print("added lidar section -> /%s (frame %s)" % (LIDAR_TOPIC, LIDAR_FRAME))
