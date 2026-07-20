# launch/sensor_fusion.launch.py
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # Substitua 'meu_pacote_robo' pelo nome real do seu pacote ROS2
    pkg_share = get_package_share_directory('meu_pacote_robo')
    ekf_config_path = os.path.join(pkg_share, 'config', 'ekf.yaml')

    ekf_local_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_local',
        output='screen',
        parameters=[ekf_config_path],
        remappings=[('odometry/filtered', 'odometry/local')]
    )

    ekf_global_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_global',
        output='screen',
        parameters=[ekf_config_path],
        remappings=[('odometry/filtered', 'odometry/global')]
    )

    navsat_transform_node = Node(
        package='robot_localization',
        executable='navsat_transform_node',
        name='navsat_transform',
        output='screen',
        parameters=[ekf_config_path],
        remappings=[
            ('imu', '/imu/data'),
            ('gps/fix', '/gps/fix'), # Nome do tópico que seu GPS publica
            ('gps/filtered', 'gps/filtered'),
            ('odometry/gps', 'odometry/gps'),
            ('odometry/filtered', 'odometry/global')
        ]
    )

    return LaunchDescription([
        ekf_local_node,
        ekf_global_node,
        navsat_transform_node
    ])