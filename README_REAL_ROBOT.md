# rocky_final: real-robot Nav2 / SLAM / autonomous mapping workspace

Derived from `/root/autonomous_mapper/rocky_ws` (simulation); the original workspaces are untouched.
Simulation parts (Gazebo, worlds, gz bridge, sim time, obstacle mover) are removed.

## Run (Jetson)

Host (encoder + IMU, ROS_DOMAIN_ID=34):
    ros2 launch it86am85_base base.launch.py
    ros2 launch witmotion_ros2 witmotion.launch.py

Docker (`rock`):
    source /root/rocky_final/env.sh
    ros2 launch rosbot_nav2_bringup nav2.launch.py                     # autonomous navigation (AMCL + Nav2, map:=...)
    ros2 launch autonomous_mapper mapping.launch.py start_mission:=false   # autonomous mapping
    ros2 launch rosbot_nav2_bringup slam_online_async.launch.py        # manual mapping

All three include `rosbot_nav2_bringup/launch/robot_base.launch.py`: robot_state_publisher (+joint_state_publisher,
`rocky.xacro`), the EKF (`params/ekf.yaml`) and the RPLIDAR C1 (`/dev/ttyUSB1`, `lidar_port:=` to change).
Switch parts off with `use_ekf:=false use_lidar:=false use_robot_description:=false` (do NOT also start
the EKF / lidar by hand, or you get duplicates).  RViz is not launched; run it on the laptop.

## Changes vs the simulation workspace
- `rosbot_description`: only the new `rocky.xacro` (Gazebo/ros2_control includes removed), meshes,
  `state-publisher.launch.py`.  `autonomous_mapper`: `sim.launch.py`, worlds, `sim/` removed.
- `/cmd_vel` is a plain `Twist` (it86am85_base subscribes to Twist): `enable_stamped_cmd_vel: false` in
  `nav2_exploration.yaml`; `exploration_server` gets `stamped_cmd_vel` (default false).
- `use_sim_time` defaults to false everywhere.
- `nav2.launch.py` uses the real robot's tuned `nav2_params.yaml` (MPPI), `ekf.yaml`, `laser_filter.yaml` (+-0.30 m box),
  `slam_toolbox_async.yaml` copied from `/root/rocky_ws`; no static map->odom (AMCL provides it).
- `slam_online_async.launch.py`: rqt_robot_steering is optional (`steering:=true`), default off.
- Frames: EKF publishes odom->base_footprint; URDF has base_footprint->base_link->lidar_1/imu_link.
- Maps from the mapper are saved to `/root/rocky_final/maps`.
