"""Start the geometric people detector (ADR 0009).

    ros2 launch offroad_perception people_detector.launch.py
    ros2 launch offroad_perception people_detector.launch.py terrain:=synthetic seed:=3

terrain and seed must match the world's (offroad_worlds/launch/world.launch.py).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from offroad_worlds.dem import DEFAULT


def generate_launch_description():
    config = PathJoinSubstitution(
        [FindPackageShare('offroad_perception'), 'config', 'people_detector.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('terrain', default_value=DEFAULT,
                              description='DEM name under offroad_worlds data/, or synthetic'),
        DeclareLaunchArgument('seed', default_value='0', description='synthetic terrain only'),
        DeclareLaunchArgument('delay_steps', default_value='0',
                              description='results published this many periods late'),
        Node(
            package='offroad_perception',
            executable='people_detector',
            output='screen',
            parameters=[config, {
                'terrain': LaunchConfiguration('terrain'),
                'seed': LaunchConfiguration('seed'),
                'delay_steps': ParameterValue(LaunchConfiguration('delay_steps'), value_type=int),
            }],
        ),
    ])
