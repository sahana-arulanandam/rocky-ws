"""Real-robot base layer shared by every Nav2 / SLAM launch file in this workspace.

Starts (all inside the docker, on the real clock):
  * robot_state_publisher + joint_state_publisher   (rocky.xacro -> static TF base_footprint/base_link/lidar_1/imu_link)
  * IMU de-duplication relay                         (/witmotion/imu -> /witmotion/imu_dedup, scripts/imu_dedup.py)
  * robot_localization EKF                          (/wheel/odometry + /witmotion/imu_dedup -> /odometry/filtered, TF odom->base_footprint)
  (The RPLIDAR is started on the host, never from this launch file.)

NOT started here (they run on the Jetson host, same ROS_DOMAIN_ID):
  * ros2 launch it86am85_base base.launch.py        (/wheel/odometry, consumes /cmd_vel)
  * ros2 launch witmotion_ros2 witmotion.launch.py  (/witmotion/imu)

Each part can be switched off, e.g. when it is already running in another terminal:
  use_ekf:=false  use_robot_description:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_bringup = get_package_share_directory('rosbot_nav2_bringup')
    pkg_description = get_package_share_directory('rosbot_description')

    args = [
        DeclareLaunchArgument('use_robot_description', default_value='true'),
        DeclareLaunchArgument('use_ekf', default_value='true'),
        DeclareLaunchArgument('ekf_params', default_value=os.path.join(pkg_bringup, 'params', 'ekf.yaml')),
    ]

    robot_description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_description, 'launch', 'state-publisher.launch.py')),
        condition=IfCondition(LaunchConfiguration('use_robot_description')))

    # The WitMotion driver re-publishes its last sample at update_rate (50 Hz) with an unchanged
    # header stamp, so each real IMU sample arrives 5 times. Drop the repeats before the EKF sees them.
    # Works from both src (symlink install) and a plain copy: scripts/ sits next to launch/.
    imu_dedup = ExecuteProcess(
        cmd=['python3', os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts', 'imu_dedup.py')],
        name='imu_dedup', output='screen',
        condition=IfCondition(LaunchConfiguration('use_ekf')))

    ekf = Node(
        package='robot_localization', executable='ekf_node', name='ekf_filter_node', output='screen',
        parameters=[LaunchConfiguration('ekf_params')],
        condition=IfCondition(LaunchConfiguration('use_ekf')))

    return LaunchDescription(args + [robot_description, imu_dedup, ekf])
