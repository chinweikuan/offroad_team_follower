"""Record one episode to <output_dir>/<episode>.npz, saved when the launch stops.

    ros2 launch offroad_observation recorder.launch.py output_dir:=/root/ws/episodes
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('output_dir', default_value='/tmp/offroad_episodes'),
        DeclareLaunchArgument('episode', default_value='',
                              description='file name without .npz; empty for the start time'),
        Node(
            package='offroad_observation', executable='episode_recorder', output='screen',
            parameters=[{
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool),
                'output_dir': LaunchConfiguration('output_dir'),
                'episode': ParameterValue(LaunchConfiguration('episode'), value_type=str),
            }]),
    ])
