"""Запуск вузла місії з параметрами з config/mission_params.yaml."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('fpv_coursework'),
        'config',
        'mission_params.yaml',
    )
    params_file = LaunchConfiguration('params_file')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='YAML-файл з параметрами місії',
        ),
        Node(
            package='fpv_coursework',
            executable='mission',
            name='flight_test',
            output='screen',
            parameters=[params_file],
        ),
    ])
