"""
Запуск вузла планування маршруту з параметрами з config/mission_params.yaml.

Аргументи route_file і smoothing перекривають YAML лише тоді, коли задані:
    ros2 launch fpv_coursework planner.launch.py smoothing:=one_pass
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

OVERRIDABLE = ('route_file', 'smoothing')


def create_node(context):
    overrides = {}
    for name in OVERRIDABLE:
        value = LaunchConfiguration(name).perform(context)
        if value:
            overrides[name] = value
    return [Node(
        package='fpv_coursework',
        executable='planner',
        name='route_planner',
        output='screen',
        parameters=[LaunchConfiguration('params_file'), overrides],
    )]


def generate_launch_description():
    share = get_package_share_directory('fpv_coursework')
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(share, 'config', 'mission_params.yaml'),
            description='YAML-файл з параметрами вузлів',
        ),
        DeclareLaunchArgument(
            'route_file', default_value='',
            description='YAML-файл маршруту (типово config/route_r03.yaml)',
        ),
        DeclareLaunchArgument(
            'smoothing', default_value='',
            description='Згладжування: none | one_pass | until_stable (типово з YAML)',
        ),
        OpaqueFunction(function=create_node),
    ])
