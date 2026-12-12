# rocky_final: command cheat sheet

Real-robot Nav2 / SLAM / autonomous-mapping workspace (docker `rocky_jazzy`, path `/root/rocky_final`).
More detail on what changed from the simulation: `README_REAL_ROBOT.md`.

## 0. Every run: start the host nodes first (Jetson host, not docker)

    ros2 launch it86am85_base base.launch.py          # encoders -> /wheel/odometry, motors <- /cmd_vel
    ros2 launch witmotion_ros2 witmotion.launch.py    # IMU -> /witmotion/imu

Then enter the docker (`rock`) and in every terminal:

    source /root/rocky_final/env.sh                    # ROS_DOMAIN_ID=34, sources this workspace

Each launch file below also starts the robot description and the EKF for you (and the lidar only with use_lidar:=true).
Do not start `ekf_node` or the lidar by hand as well. RViz is not started (headless); run it on the laptop.

Optional arguments for all three launch files:

| Argument | Default | Meaning |
|---|---|---|
| `use_ekf` | true | start the EKF (set false if it is already running) |
| `use_lidar` | false | start the RPLIDAR C1 from the docker (default off: the lidar is launched on the host; use_lidar:=true if not) |
| `use_robot_description` | true | start robot_state_publisher / joint_state_publisher |
| `lidar_port` | /dev/ttyUSB1 | lidar serial port |

## 1. Autonomous navigation (localize on a saved map and navigate)

    ros2 launch rosbot_nav2_bringup nav2.launch.py                 # default map: openaudi.yaml
    ros2 launch rosbot_nav2_bringup nav2.launch.py map:=/path/to/map.yaml

- Starts: robot description, EKF, lidar, laser filter, AMCL + map server + Nav2.
- Give the initial pose from the laptop's RViz (2D Pose Estimate) or publish `/initialpose`, then send goals.
- Maps shipped with the package: `src/rosbot_nav2_bringup/maps/`.

## 2. Autonomous mapping (robot explores and builds the map itself)

    ros2 launch autonomous_mapper mapping.launch.py start_mission:=false    # wait for the operator
    ros2 launch autonomous_mapper mapping.launch.py mode:=global            # start exploring immediately
    ros2 launch autonomous_mapper mapping.launch.py mode:=room return_to_start:=true

Operator console (second terminal, same `env.sh`, docker or laptop):

    ros2 run autonomous_mapper mission_cli
      > start global --return        # or: start room --return
      > approve                      # after inspecting the map
      > save my_map_name             # saved to /root/rocky_final/maps/<name>/ (never overwrites)

- Starts: robot description, EKF, lidar, laser filter, SLAM Toolbox (mapping), Nav2 servers, exploration server, map transfer server.
- Laptop view (optional): `ros2 launch autonomous_mapper operator.launch.py`.
- Full documentation: `src/autonomous_mapper/README.md`, `AUTONOMOUS_MAPPER_QUICKSTART.md`.

## 3. Manual mapping (you drive, SLAM Toolbox maps)

    ros2 launch rosbot_nav2_bringup slam_online_async.launch.py
    ros2 launch rosbot_nav2_bringup slam_online_async.launch.py steering:=true   # also opens rqt_robot_steering (needs a display)

Drive with your usual teleop (publishes `/cmd_vel`), watch the map in RViz on the laptop, then save:

    ros2 run nav2_map_server map_saver_cli -f /root/rocky_final/src/rosbot_nav2_bringup/maps/mapname

(If saving fails, wait a few seconds and retry. Rebuild afterwards with `colcon build --symlink-install` if you want the map installed into the package share.)

## 4. Useful checks

    ros2 topic list | grep -E "wheel/odometry|witmotion|scan|odometry/filtered"   # host + docker see each other?
    ros2 run tf2_tools view_frames                                                # odom -> base_footprint -> base_link -> lidar_1
    ros2 lifecycle get /amcl            # navigation: also /controller_server, /planner_server, /bt_navigator, ...

## 5. Rebuild

    cd /root/rocky_final && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install

## 6. Troubleshooting notes (found during the first real-robot navigation test)

- **Nav2 aborts bringup / planner, bt_navigator, collision_monitor stay `inactive`:** the global costmap needs the
  `map->odom` transform, which AMCL only publishes after an initial pose. `global_costmap.initial_transform_timeout`
  is now 900 s, so Nav2 simply waits; give the pose (RViz 2D Pose Estimate or `/initialpose`) and everything activates.
- **Costmap warnings "Sensor origin ... out of map bounds", planner "Failed to create plan":** the EKF output had
  diverged (`/odometry/filtered` y running away while the wheels were still). Fixed in `ekf.yaml` by fusing `vy = 0`
  and a tight `process_noise_covariance` for vy/ay. Quick check: `ros2 topic echo /odometry/filtered --field pose.pose.position`
  must stay put when the robot is stationary.
- **Planner fails even for nearby goals:** the robot is not inside free space of the loaded map (wrong `map:=` or wrong initial pose).
- Do not start a second EKF / lidar / state-publisher (check `ros2 node list` for duplicates). Stop launches with Ctrl-C;
  `kill -INT` on the launch process can leave orphans (`ps -eo pid,args | grep ekf_node`).
- The lidar must be running (host or `use_lidar:=true`); with no `/scan` the laser filter warns about frame `lidar_1`.
- **Wrong workspace in the terminal:** `~/.bashrc` sources `/root/rocky_ws`. After `source /root/rocky_final/env.sh` it must print
  `rocky_final active: /root/rocky_final/install/rosbot_nav2_bringup`. Never `source ~/.bashrc` (alias `s`) afterwards, and
  don't run `rosbot_description state-publisher.launch.py` / `ekf_node` by hand next to `nav2.launch.py`
  (duplicate `robot_state_publisher` / `ekf_filter_node` in `ros2 node list` = something extra is still running).
- Old `rocky_ws` symptoms: lidar crash `80008004` (second driver on the host's port), RViz shows only the map,
  "Invalid frame ID odom" loops, AMCL "Message Filter dropping message: frame 'lidar_1'".
