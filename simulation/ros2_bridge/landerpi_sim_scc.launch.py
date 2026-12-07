"""
landerpi_sim_scc.launch.py - landerpi_sim.launch.py for BU SCC (2026-12-07): the same nodes WITHOUT the two lidar
filters (Hiwonder's lidar filter config is not on the SCC; the lane mission does not use /scan) and without Zenoh
(ROS settings: simulation/scc/ros_env.sh). Starts landerpi_sim_bridge.py, sim_kinematics_node.py,
robot_state_publisher (URDF) and the depth-camera optical-frame static TF, as the laptop launch file does.

Run (ROS 2 container, after Isaac Sim is playing the scene):
  simulation/scc/ros_run.sh ros2 launch simulation/ros2_bridge/landerpi_sim_scc.launch.py
"""
import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(HERE, "..", "isaacsim", "robots", "landerpi_mecanum_mass.urdf")


def generate_launch_description():
    for f in (os.path.join(HERE, "landerpi_sim_bridge.py"), os.path.join(HERE, "sim_kinematics_node.py"), URDF):
        if not os.path.exists(f):
            raise FileNotFoundError(f)
    return LaunchDescription([
        ExecuteProcess(cmd=["python3", os.path.join(HERE, "landerpi_sim_bridge.py")],
                       name="landerpi_sim_bridge", output="screen"),
        ExecuteProcess(cmd=["python3", os.path.join(HERE, "sim_kinematics_node.py")],
                       name="sim_kinematics", output="screen"),
        Node(package="robot_state_publisher", executable="robot_state_publisher", name="robot_state_publisher",
             output="screen", parameters=[{"robot_description": open(URDF).read(), "use_sim_time": True}]),
        Node(package="tf2_ros", executable="static_transform_publisher", name="depth_camera_optical_tf",
             output="screen", parameters=[{"use_sim_time": True}],
             arguments=["--x", "0", "--y", "0", "--z", "0", "--roll", "-1.5707963", "--pitch", "0",
                        "--yaw", "-1.5707963", "--frame-id", "depth_cam_link", "--child-frame-id", "depth_camera_link"]),
    ])
