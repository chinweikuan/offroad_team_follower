"""Start the shared safety filter (ADR 0014).

    ros2 launch offroad_safety safety_filter.launch.py

Methods publish on /cmd_vel_raw; the filter publishes on /cmd_vel and /safety/filter.
Needs /odom, the observation's costmap (offroad_observation) and /team/detections.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    config = PathJoinSubstitution(
        [FindPackageShare('offroad_safety'), 'config', 'safety_filter.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(package='offroad_safety', executable='safety_filter', output='screen',
             parameters=[config, {'use_sim_time': use_sim_time}]),
    ])
