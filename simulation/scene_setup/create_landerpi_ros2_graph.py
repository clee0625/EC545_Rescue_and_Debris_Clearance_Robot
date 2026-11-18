# create_landerpi_ros2_graph.py - ONE-TIME SETUP: ROS 2 Action Graph for the LanderPi (Isaac Sim 6.1, Script Editor)
#
# Run once with the simulation STOPPED. Creates /LanderPi_ROS2 (refuses if it already exists):
#   subscribes  joint_command  (sensor_msgs/JointState)  -> Articulation Controller (wheels: velocity, arm/jaws: position)
#   publishes   joint_states   (sensor_msgs/JointState)
#   publishes   odom           (nav_msgs/Odometry, ground truth of base_link, frames odom -> base_footprint)
#   publishes   clock          (rosgraph_msgs/Clock, simulation time)
# Node types / attribute names from the Isaac Sim 6.1 docs (ROS 2 Joint Control tutorial and node reference pages).

import omni.graph.core as og
import omni.usd
from pxr import Sdf, UsdPhysics

GRAPH = "/LanderPi_ROS2"
stage = omni.usd.get_context().get_stage()
root = next(p for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI))
base = next(p for p in stage.Traverse() if p.GetName() == "base_link" and p.HasAPI(UsdPhysics.RigidBodyAPI))
print("articulation root:", root.GetPath(), "| chassis:", base.GetPath())

if stage.GetPrimAtPath(GRAPH).IsValid():
    print("graph already exists at", GRAPH, "- nothing created")
else:
    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": GRAPH, "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                ("Tick", "omni.graph.action.OnPlaybackTick"),
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("SimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("PubClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
                ("SubCmd", "isaacsim.ros2.bridge.ROS2SubscribeJointState"),
                ("ArtCtrl", "isaacsim.core.nodes.IsaacArticulationController"),
                ("ReadJoints", "isaacsim.sensors.physics.IsaacReadJointState"),
                ("PubJoints", "isaacsim.ros2.bridge.ROS2PublishJointState"),
                ("Odom", "isaacsim.core.nodes.IsaacComputeOdometry"),
                ("PubOdom", "isaacsim.ros2.bridge.ROS2PublishOdometry"),
            ],
            keys.CONNECT: [
                ("Tick.outputs:tick", "PubClock.inputs:execIn"),
                ("Tick.outputs:tick", "SubCmd.inputs:execIn"),
                ("Tick.outputs:tick", "ArtCtrl.inputs:execIn"),
                ("Tick.outputs:tick", "ReadJoints.inputs:execIn"),
                ("Tick.outputs:tick", "Odom.inputs:execIn"),
                ("ReadJoints.outputs:execOut", "PubJoints.inputs:execIn"),
                ("Odom.outputs:execOut", "PubOdom.inputs:execIn"),
                ("Context.outputs:context", "PubClock.inputs:context"),
                ("Context.outputs:context", "SubCmd.inputs:context"),
                ("Context.outputs:context", "PubJoints.inputs:context"),
                ("Context.outputs:context", "PubOdom.inputs:context"),
                ("SimTime.outputs:simulationTime", "PubClock.inputs:timeStamp"),
                ("SimTime.outputs:simulationTime", "PubJoints.inputs:timeStamp"),
                ("SimTime.outputs:simulationTime", "PubOdom.inputs:timeStamp"),
                ("SubCmd.outputs:jointNames", "ArtCtrl.inputs:jointNames"),
                ("SubCmd.outputs:positionCommand", "ArtCtrl.inputs:positionCommand"),
                ("SubCmd.outputs:velocityCommand", "ArtCtrl.inputs:velocityCommand"),
                ("SubCmd.outputs:effortCommand", "ArtCtrl.inputs:effortCommand"),
                ("ReadJoints.outputs:jointNames", "PubJoints.inputs:jointNames"),
                ("ReadJoints.outputs:jointPositions", "PubJoints.inputs:jointPositions"),
                ("ReadJoints.outputs:jointVelocities", "PubJoints.inputs:jointVelocities"),
                ("ReadJoints.outputs:jointEfforts", "PubJoints.inputs:jointEfforts"),
                ("ReadJoints.outputs:jointDofTypes", "PubJoints.inputs:jointDofTypes"),
                ("ReadJoints.outputs:stageMetersPerUnit", "PubJoints.inputs:stageMetersPerUnit"),
                ("Odom.outputs:position", "PubOdom.inputs:position"),
                ("Odom.outputs:orientation", "PubOdom.inputs:orientation"),
                ("Odom.outputs:linearVelocity", "PubOdom.inputs:linearVelocity"),
                ("Odom.outputs:angularVelocity", "PubOdom.inputs:angularVelocity"),
            ],
            keys.SET_VALUES: [
                ("SimTime.inputs:resetOnStop", True),
                ("PubClock.inputs:topicName", "clock"),
                ("SubCmd.inputs:topicName", "joint_command"),
                ("ArtCtrl.inputs:targetPrim", [Sdf.Path(str(root.GetPath()))]),
                ("ReadJoints.inputs:prim", [Sdf.Path(str(root.GetPath()))]),
                ("PubJoints.inputs:topicName", "joint_states"),
                ("Odom.inputs:chassisPrim", [Sdf.Path(str(base.GetPath()))]),
                ("PubOdom.inputs:topicName", "odom"),
                ("PubOdom.inputs:odomFrameId", "odom"),
                ("PubOdom.inputs:chassisFrameId", "base_footprint"),
            ],
        },
    )
    print("created", GRAPH, "- topics: joint_command (in), joint_states, odom, clock (out)")
