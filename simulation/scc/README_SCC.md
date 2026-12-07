# EC545 simulation on BU SCC (2026-12-07)

Isaac Sim 6.2 (Isaac Lab container) + ROS 2 Jazzy (separate container) on one OnDemand desktop GPU node.

## One-time setup (done 2026-12-07)

| What | Where |
|---|---|
| Isaac Lab container (Isaac Sim 6.2) | `/projectnb/ece601/EC601_Manimo/containers/isaaclab.sif` |
| ROS 2 container: `singularity pull ros_jazzy.sif docker://ros:jazzy-ros-base` | `/projectnb/ece601/EC601_Manimo/containers/ros_jazzy.sif` |
| Hiwonder messages (`simulation/hiwonder_msgs_src/*`), built with `colcon build` in the ROS container | `/projectnb/ece601/EC601_Manimo/ros_ws` |
| Brian Gregor's (BU RCS) `run_vulkan.sh`: the container sees only the assigned GPU | `/projectnb/ece601/EC601_Manimo/vulkan_test` |
| GUI launcher (`run_vulkan.sh --nolocal exec` + the cache mounts of `isaaclab_run.sh`) | `/projectnb/ece601/EC601_Manimo/scripts/isaacsim_gui_vulkan.sh` |
| This repo | `/projectnb/ece601/EC601_Manimo/EC545` |

`--nolocal` is required: without it the SCC `/usr/local` hides the container's `/usr/local/lib/libcarb.env.shim.so`.

## Each session

1. OnDemand desktop with a GPU and `-v COMPUTE_MODE=Default` in the extra qsub arguments.
2. Terminal 1, Isaac Sim with ROS 2: `simulation/scc/isaacsim_ros.sh` (from the repo folder). Ignore the repeated
   OmniHub warnings; wait for "app ready". File > Open `simulation/isaacsim/LanderPi_rescue.usd`, press Play.
3. Terminal 2, the bridge: `simulation/scc/ros_run.sh ros2 launch simulation/ros2_bridge/landerpi_sim_scc.launch.py`
   (restart it after every Isaac Sim Stop -> Play).
4. Terminal 3, check: `simulation/scc/ros_run.sh ros2 topic list` shows `/clock`, `/odom`, `/ascamera/...`,
   `/kinematics/...`; then the mission:
   `simulation/scc/ros_run.sh env LANE_COLOR=yellow python3 simulation/mission/clear_lane_v11.py --cubes 2`

ROS settings (domain 77, localhost discovery, Fast DDS over UDP only) are in `simulation/scc/ros_env.sh`.
