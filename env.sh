#!/bin/bash
# Source this in every terminal that uses rocky_final:   source /root/rocky_final/env.sh
# It first removes other workspaces (e.g. /root/rocky_ws, sourced by ~/.bashrc) from the ROS search path,
# so the packages of rocky_final are the only ones used.  Do not 'source ~/.bashrc' afterwards.
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH AMENT_CURRENT_PREFIX
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=34
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# Container <-> Jetson host: shared-memory DDS transport cannot cross the container /dev/shm boundary.
export FASTRTPS_DEFAULT_PROFILES_FILE=/root/rocky_final/config/fastrtps_udp_only.xml
if [ -f /root/rocky_final/install/setup.bash ]; then
  source /root/rocky_final/install/setup.bash
  echo "rocky_final active: $(ros2 pkg prefix rosbot_nav2_bringup 2>/dev/null)"
else
  echo "rocky_final is not built yet (colcon build in /root/rocky_final)"
fi
