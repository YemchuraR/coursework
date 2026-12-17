"""
Вузол місії з параметрами з config/mission_params.yaml.

route_file, smoothing, results_file перекривають YAML, лише якщо задані (експерименти Т5):
    ros2 launch fpv_coursework mission.launch.py smoothing:=one_pass results_file:=/шлях/run.json
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

OVERRIDES = ('route_file', 'smoothing', 'results_file')


def mission_node(context):
    values = {name: LaunchConfiguration(name).perform(context) for name in OVERRIDES}
    return [Node(package='fpv_coursework', executable='mission', name='flight_test',
                 output='screen', parameters=[LaunchConfiguration('params_file'),
                                              {k: v for k, v in values.items() if v}])]


def generate_launch_description():
    params = os.path.join(get_package_share_directory('fpv_coursework'),
                          'config', 'mission_params.yaml')
    return LaunchDescription(
        [DeclareLaunchArgument('params_file', default_value=params)]
        + [DeclareLaunchArgument(name, default_value='') for name in OVERRIDES]
        + [OpaqueFunction(function=mission_node)])
