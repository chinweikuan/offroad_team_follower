"""The controller node (ADR 0018) with RPP or MPPI: controller:=rpp or controller:=mppi.

Its costmap reads the terrain map on grid_map_topic: the map from point clouds
(/terrain/grid_map) by default, or the teacher's (/teacher/terrain/grid_map, ADR 0018).
It publishes its command on cmd_vel_topic: /cmd_vel_raw, through the safety filter, to
drive; /teacher/cmd_vel for the teacher in shadow mode, recorded but not sent.
"""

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
    lockstep = context.launch_configurations.get('lockstep', 'false').lower() == 'true'
    # Lockstep (ADR 0024): the node updates its costmap in each tick; Nav2's own loop off.
    extra = [str(config / 'lockstep.yaml')] if lockstep else []
    return [Node(package='offroad_control', executable='controller_node', output='screen',
                 namespace=context.launch_configurations['namespace'],
                 parameters=[str(config / 'costmap.yaml'), str(config / f'{controller}.yaml'),
                             *extra,
                             {'terrain_layer.grid_map_topic':
                              context.launch_configurations['grid_map_topic'],
                              'cmd_vel_topic': context.launch_configurations['cmd_vel_topic'],
                              'lockstep': lockstep}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('controller', default_value='rpp', description=str(CONTROLLERS)),
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('grid_map_topic', default_value='/terrain/grid_map',
                              description="the terrain map the controller's costmap reads"),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel_raw',
                              description='where the command goes'),
        OpaqueFunction(function=nodes),
    ])
