"""Headless autonomous-mapping stack for the real robot (Jetson docker).

Also starts the robot description, EKF and RPLIDAR (rosbot_nav2_bringup/robot_base.launch.py);
encoder + IMU nodes must already be running on the Jetson host.

  ros2 launch autonomous_mapper mapping.launch.py mode:=global
  ros2 launch autonomous_mapper mapping.launch.py mode:=room return_to_start:=true
  ros2 launch autonomous_mapper mapping.launch.py start_mission:=false   # start later from the laptop console

Starts: laser self-filter, SLAM Toolbox (mapping), the Nav2 servers needed for
navigation, the Nav2 map saver, the exploration server and the map transfer
server.  No RViz, no AMCL, no static map: RViz runs on the laptop
(`ros2 launch autonomous_mapper operator.launch.py`).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile, ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('autonomous_mapper')
    cfg = os.path.join(pkg, 'config')

    use_sim_time = LaunchConfiguration('use_sim_time')
    sim_time = {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}
    nav2_params = ParameterFile(LaunchConfiguration('nav2_params'), allow_substs=True)
    explore_params = LaunchConfiguration('params_file')

    args = [
        DeclareLaunchArgument('mode', default_value='global', choices=['global', 'room'],
                              description='Exploration mode'),
        DeclareLaunchArgument('start_mission', default_value='true',
                              description='Start the mission immediately; false = wait for the operator console'),
        DeclareLaunchArgument('return_to_start', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(cfg, 'exploration.yaml')),
        DeclareLaunchArgument('nav2_params', default_value=os.path.join(cfg, 'nav2_exploration.yaml')),
        DeclareLaunchArgument('slam_params', default_value=os.path.join(cfg, 'slam_mapping.yaml')),
        DeclareLaunchArgument('use_ekf', default_value='true'),
        DeclareLaunchArgument('use_robot_description', default_value='true'),
        DeclareLaunchArgument('log_level', default_value='warn',
                              description='Log level of the Nav2 / SLAM nodes'),
    ]
    lvl = ['--ros-args', '--log-level', LaunchConfiguration('log_level')]
    tf_remaps = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    robot_base = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('rosbot_nav2_bringup'), 'launch', 'robot_base.launch.py')),
        launch_arguments={k: LaunchConfiguration(k) for k in
                          ('use_ekf', 'use_robot_description')}.items())

    laser_filter = Node(
        package='laser_filters', executable='scan_to_scan_filter_chain', output='screen',
        parameters=[os.path.join(cfg, 'laser_filter.yaml'), sim_time],
        remappings=[('scan', '/scan'), ('scan_filtered', '/scan_filtered')], arguments=lvl)

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
        # 'autostart' here is SLAM Toolbox's own lifecycle autostart (not the mission's)
        launch_arguments={'use_sim_time': use_sim_time, 'autostart': 'true',
                          'use_lifecycle_manager': 'false',
                          'slam_params_file': LaunchConfiguration('slam_params')}.items())

    def nav2(package, executable, name, remaps=()):
        return Node(package=package, executable=executable, name=name, output='screen',
                    parameters=[nav2_params, sim_time], remappings=tf_remaps + list(remaps),
                    arguments=lvl)

    nav_nodes = [
        nav2('nav2_controller', 'controller_server', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
        nav2('nav2_planner', 'planner_server', 'planner_server'),
        nav2('nav2_behaviors', 'behavior_server', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
        nav2('nav2_bt_navigator', 'bt_navigator', 'bt_navigator'),
        nav2('nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother',
             [('cmd_vel', 'cmd_vel_nav')]),
        nav2('nav2_collision_monitor', 'collision_monitor', 'collision_monitor'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen', arguments=lvl,
             parameters=[sim_time, {'autostart': True, 'bond_timeout': 10.0, 'node_names': [
                 'controller_server', 'planner_server', 'behavior_server', 'velocity_smoother',
                 'collision_monitor', 'bt_navigator']}]),
        nav2('nav2_map_server', 'map_saver_server', 'map_saver'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_map_saver', output='screen', arguments=lvl,
             parameters=[sim_time, {'autostart': True, 'node_names': ['map_saver']}]),
    ]

    explorer = Node(
        package='autonomous_mapper', executable='exploration_server', output='screen',
        parameters=[explore_params, {
            'mode': LaunchConfiguration('mode'),
            'autostart': ParameterValue(LaunchConfiguration('start_mission'), value_type=bool),
            'return_to_start': ParameterValue(LaunchConfiguration('return_to_start'), value_type=bool),
        }])
    transfer = Node(package='autonomous_mapper', executable='map_transfer_server', output='screen',
                    parameters=[explore_params])

    # when the mission is over the exploration server exits and takes the whole stack down
    stop_all = RegisterEventHandler(OnProcessExit(
        target_action=explorer, on_exit=[EmitEvent(event=Shutdown(reason='mission finished'))]))

    # keeps linear speed commands in 0.17-0.22 m/s and drops tiny values (see the script)
    cmd_shaper = ExecuteProcess(
        cmd=['python3', os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts', 'cmd_shaper.py')],
        name='cmd_shaper', output='screen')

    return LaunchDescription(args + [robot_base, laser_filter, slam, cmd_shaper] + nav_nodes
                             + [explorer, transfer, stop_all])
