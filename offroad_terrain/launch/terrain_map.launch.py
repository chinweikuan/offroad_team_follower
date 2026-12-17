"""Start the terrain map node.

    ros2 launch offroad_terrain terrain_map.launch.py

lockstep_delay: in lockstep (ADR 0024), the perception's delay, s.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('lockstep_delay', default_value='0.1'),
        Node(
            package='offroad_terrain',
            executable='terrain_map_node',
            output='screen',
            parameters=[PathJoinSubstitution(
                [FindPackageShare('offroad_terrain'), 'config', 'terrain_map.yaml']),
                {'lockstep_delay': ParameterValue(LaunchConfiguration('lockstep_delay'),
                                                  value_type=float)}],
        ),
    ])
