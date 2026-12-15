"""
Запуск вузла місії з параметрами з config/mission_params.yaml.

Аргументи перекривають YAML лише тоді, коли задані (для експериментів Т5):
    ros2 launch fpv_coursework mission.launch.py smoothing:=one_pass
        results_file:=/шлях/run.json  (в одному рядку)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

OVERRIDABLE = {
    'route_file': 'YAML-файл маршруту (типово config/route_r03.yaml)',
    'smoothing': 'Згладжування: none | one_pass | until_stable (типово з YAML)',
    'results_file': 'JSON-файл результатів польоту (типово не зберігається)',
}


def create_node(context):
    overrides = {}
    for name in OVERRIDABLE:
        value = LaunchConfiguration(name).perform(context)
        if value:
            overrides[name] = value
    return [Node(
        package='fpv_coursework',
        executable='mission',
        name='flight_test',
        output='screen',
        parameters=[LaunchConfiguration('params_file'), overrides],
    )]


def generate_launch_description():
    share = get_package_share_directory('fpv_coursework')
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(share, 'config', 'mission_params.yaml'),
            description='YAML-файл з параметрами місії',
        ),
        *[DeclareLaunchArgument(name, default_value='', description=text)
          for name, text in OVERRIDABLE.items()],
        OpaqueFunction(function=create_node),
    ])
