#!/bin/bash
# EC545 on BU SCC: run one command in the ROS 2 Jazzy container ($PROJ/containers/ros_jazzy.sif = docker://ros:jazzy-ros-base)
# with the Hiwonder messages ($PROJ/ros_ws, colcon-built) and the same ROS settings as Isaac Sim (ros_env.sh).
# The command starts in the repo folder. Environment variables for the command go through env, e.g.
#   ros_run.sh ros2 topic list
#   ros_run.sh ros2 launch simulation/ros2_bridge/landerpi_sim_scc.launch.py
#   ros_run.sh env LANE_COLOR=yellow python3 simulation/mission/clear_lane_v11.py --cubes 2
PROJ=${PROJ:?"export PROJ=<your SCC project folder> first"}
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(cd "$HERE/../.." && pwd)
exec singularity exec -B $PROJ -B /scratch $PROJ/containers/ros_jazzy.sif bash -c '
  source /opt/ros/jazzy/setup.bash
  source '"$PROJ"'/ros_ws/install/setup.bash
  source '"$HERE"'/ros_env.sh
  cd '"$REPO"'
  exec "$@"' bash "$@"
