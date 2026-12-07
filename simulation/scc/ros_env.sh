# EC545 on BU SCC: ROS 2 settings shared by Isaac Sim (isaacsim_ros.sh) and the ROS 2 container (ros_run.sh).
# Both sides must use the same values or they will not see each other.
export ROS_DOMAIN_ID=77                        # not the default 0: other users' ROS traffic on the same node stays out (choice)
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST # discovery only on this node
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp     # the ROS container's default; Isaac Sim's own Jazzy libraries include it
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4        # no shared-memory transport: the two containers may not share /dev/shm
export RUST_LOG=off
