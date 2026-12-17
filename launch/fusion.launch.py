"""Start the EKF with config/ekf.yaml."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('sensor_fusion_cpp'), 'config', 'ekf.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(
            package='sensor_fusion_cpp', executable='fusion_node', name='sensor_fusion_node',
            parameters=[config, {'use_sim_time': LaunchConfiguration('use_sim_time')}],
            output='screen'),
    ])
