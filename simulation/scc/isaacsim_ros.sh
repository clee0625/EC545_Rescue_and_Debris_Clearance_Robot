#!/bin/bash
# EC545 on BU SCC: Isaac Sim GUI with its ROS 2 bridge on, through BU RCS's run_vulkan.sh
# ($PROJ/scripts/isaacsim_gui_vulkan.sh: only the assigned GPU is visible; needs an OnDemand desktop started with
# -v COMPUTE_MODE=Default). Uses Isaac Sim's own ROS 2 Jazzy libraries (no ROS install needed in this container).
# Then: File > Open  $PROJ/EC545/simulation/isaacsim/LanderPi_rescue.usd  -> Play.
PROJ=${PROJ:?"export PROJ=<your SCC project folder> first"}
HERE=$(cd "$(dirname "$0")" && pwd)
# run_vulkan.sh starts the container with --contain (a private /dev/shm): ROS 2 (Fast DDS) then puts its data where the
# ROS container cannot see it (2026-12-07: topics listed, no message arrived). Share the node's /dev/shm.
export SINGULARITY_BIND=/dev/shm APPTAINER_BIND=/dev/shm
exec $PROJ/scripts/isaacsim_gui_vulkan.sh bash -c "
  source $HERE/ros_env.sh
  export ROS_DISTRO=jazzy
  export LD_LIBRARY_PATH=\${LD_LIBRARY_PATH}:/isaac-sim/exts/isaacsim.ros2.core/jazzy/lib
  ls /isaac-sim/exts/isaacsim.ros2.core/jazzy/lib/librmw_fastrtps_cpp.so >/dev/null || echo 'WARNING: librmw_fastrtps_cpp.so not found in Isaac Sim'
  exec /isaac-sim/isaac-sim.sh --enable isaacsim.ros2.bridge"
