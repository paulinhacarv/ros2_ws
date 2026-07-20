# launch/sensor_fusion.launch.py
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('fusao_sensores')  # nome real do pacote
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
            ('imu/data', '/imu/data'),
            ('gps/fix', '/gps/fix'),
            ('odometry/filtered', 'odometry/local'),   # <-- faltava essa linha
            ('gps/filtered', 'gps/filtered'),
            ('odometry/gps', 'odometry/gps'),
        ]
    )

    return LaunchDescription([
        ekf_local_node,
        ekf_global_node,
        navsat_transform_node
    ])