"""
Launch file to bring up robot_state_publisher (from XACRO) and robot_localization EKF.

Usage:
  ros2 launch sabertooth_controller ekf_bringup.launch.py

Notes:
  - Adjust topic names in `config/ekf.yaml` if your IMU/GPS publish to different topics.
  - If you want to fuse raw GPS (sensor_msgs/NavSatFix), run `navsat_transform_node` from robot_localization
    to convert NavSatFix -> Odometry and then point EKF to that odometry topic.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.substitutions import Command
from launch_ros.actions import Node
from launch.substitutions import FindExecutable
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_share = get_package_share_directory('sabertooth_controller')

    xacro_file = os.path.join(pkg_share, 'urdf', 'robot_6x6.xacro')
    ekf_yaml = os.path.join(pkg_share, 'config', 'ekf.yaml')

    # Generate robot_description from xacro
    robot_description = {'robot_description': Command([FindExecutable(name='xacro'), ' ', xacro_file])}

    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[robot_description]
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_yaml]
    )
    navsat_node = Node(
        package='robot_localization',
        executable='navsat_transform_node',
        name='navsat_transform',
        output='screen',
        parameters=[ekf_yaml], # Lê as configs do mesmo ficheiro
        remappings=[
            ('imu/data', '/imu/data'),       
            ('gps/fix', '/gps/fix'),         
            ('odometry/filtered', '/odometry/filtered') # Feedback do EKF
        ]
    )
    
    return LaunchDescription([
        rsp_node,
        ekf_node,
        navsat_node,
    ])
