"""Start the terrain map node.

    ros2 launch offroad_terrain terrain_map.launch.py
"""

from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='offroad_terrain',
            executable='terrain_map_node',
            output='screen',
            parameters=[PathJoinSubstitution(
                [FindPackageShare('offroad_terrain'), 'config', 'terrain_map.yaml'])],
        ),
    ])
