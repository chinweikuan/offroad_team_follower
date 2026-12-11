"""The controller node (ADR 0018) with RPP or MPPI: controller:=rpp or controller:=mppi."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node

CONTROLLERS = ('rpp', 'mppi')


def nodes(context):
    controller = context.launch_configurations['controller']
    if controller not in CONTROLLERS:
        raise ValueError(f'controller {controller}: expected one of {CONTROLLERS}')
    config = Path(get_package_share_directory('offroad_control')) / 'config'
    return [Node(package='offroad_control', executable='controller_node', output='screen',
                 namespace=context.launch_configurations['namespace'],
                 parameters=[str(config / 'costmap.yaml'), str(config / f'{controller}.yaml')])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('controller', default_value='rpp', description=str(CONTROLLERS)),
        DeclareLaunchArgument('namespace', default_value=''),
        OpaqueFunction(function=nodes),
    ])
