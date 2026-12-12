"""Autonomous navigation on the real robot (AMCL on a saved map + Nav2), headless.

  ros2 launch rosbot_nav2_bringup nav2.launch.py
  ros2 launch rosbot_nav2_bringup nav2.launch.py map:=/path/to/map.yaml

Includes the robot description, EKF and RPLIDAR (robot_base.launch.py) and the laser self-filter.
Encoder + IMU must already be running on the Jetson host.  No RViz here: run it on the laptop.
Give the initial pose (2D Pose Estimate) from the laptop's RViz, or publish /initialpose.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_nav2_dir = get_package_share_directory('nav2_bringup')
    pkg_rosbot = get_package_share_directory('rosbot_nav2_bringup')

    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')

    args = [
        DeclareLaunchArgument('use_sim_time', default_value='False'),
        DeclareLaunchArgument('autostart', default_value='True'),
        DeclareLaunchArgument('map', default_value=os.path.join(pkg_rosbot, 'maps', 'openaudi.yaml')),
        DeclareLaunchArgument('params_file', default_value=os.path.join(pkg_rosbot, 'params', 'nav2_params.yaml')),
        DeclareLaunchArgument('use_ekf', default_value='true'),
        DeclareLaunchArgument('use_robot_description', default_value='true'),
    ]

    robot_base = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_rosbot, 'launch', 'robot_base.launch.py')),
        launch_arguments={k: LaunchConfiguration(k) for k in
                          ('use_ekf', 'use_robot_description')}.items())

    laser_filter_node = Node(
        package='laser_filters', executable='scan_to_scan_filter_chain', output='screen',
        parameters=[os.path.join(pkg_rosbot, 'params', 'laser_filter.yaml')],
        remappings=[('scan', '/scan'), ('scan_filtered', '/scan_filtered')])

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_nav2_dir, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'map': LaunchConfiguration('map'),
            'params_file': LaunchConfiguration('params_file'),
            'package_path': pkg_rosbot,
        }.items())

    # AMCL publishes map->odom: no static map->odom transform here
    return LaunchDescription(args + [robot_base, laser_filter_node, nav2])
