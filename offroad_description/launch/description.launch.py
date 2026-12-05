"""Publish the robot description and its TF tree with robot_state_publisher.

    ros2 launch offroad_description description.launch.py sim:=true use_sim_time:=true

extra_sensors:=true adds the lidar and the RGB-D camera to the Gazebo model (ADR 0009).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import (
    Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim = LaunchConfiguration('sim')
    use_sim_time = LaunchConfiguration('use_sim_time')
    extra_sensors = LaunchConfiguration('extra_sensors')

    model = PathJoinSubstitution([
        FindPackageShare('offroad_description'), 'urdf',
        PythonExpression(["'go2_sim.urdf.xacro' if '", sim, "' == 'true' else 'go2.urdf.xacro'"]),
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'sim', default_value='false',
            description='Use the Gazebo model (wheeled stand-in and sensors)'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use the simulation clock'),
        DeclareLaunchArgument(
            'extra_sensors', default_value='false',
            description='Gazebo model only: add the lidar and the RGB-D camera'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': ParameterValue(
                    Command(['xacro ', model, ' extra_sensors:=', extra_sensors]),
                    value_type=str),
                'use_sim_time': use_sim_time,
            }],
        ),
    ])
