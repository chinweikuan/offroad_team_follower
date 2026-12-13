"""Start the teacher's terrain map node (ADR 0018) on a real terrain's DEM.

    ros2 launch offroad_terrain teacher_terrain_map.launch.py [terrain:=weasel_trail_c]

The DEM's heights and size come from offroad_worlds' data, the same files the world is
built from (offroad_worlds/dem.py).
"""

import json

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from offroad_worlds.dem import DATA, DEFAULT


def dem_parameters(name: str) -> dict:
    folder = DATA / name
    if not (folder / 'heights.npy').is_file():
        raise ValueError(f'terrain {name}: the teacher map needs a DEM, none in {folder}')
    meta = json.loads((folder / 'meta.json').read_text())
    return {
        'dem_heights': str(folder / 'heights.npy'),
        'dem_length_x': float(meta['length_x']),
        'dem_length_y': float(meta['length_y']),
        'dem_cell': float(meta['cell']),
    }


def launch_setup(context):
    return [Node(
        package='offroad_terrain',
        executable='teacher_terrain_map_node',
        output='screen',
        parameters=[
            PathJoinSubstitution(
                [FindPackageShare('offroad_terrain'), 'config', 'teacher_terrain_map.yaml']),
            dem_parameters(LaunchConfiguration('terrain').perform(context)),
        ],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('terrain', default_value=DEFAULT,
                              description='a real terrain in offroad_worlds/data'),
        OpaqueFunction(function=launch_setup),
    ])
