"""Spawn the robot into a running Gazebo world and bridge its topics to ROS.

Start the world first, then:
    ros2 launch offroad_description spawn.launch.py x:=0 y:=0 z:=0.05

The model's origin is base_footprint, which is on the ground, so z is the ground height
at (x, y) plus a small margin.

On a slope, set roll and pitch (radians) so the robot starts parallel to the ground with
all four wheels down. Dropped level onto a slope, it lands on one wheel first and can
tip over (ADR 0005). offroad_worlds computes this pose from the terrain.

extra_sensors:=true adds the lidar and the RGB-D camera and bridges their topics. They
are off by default: people are detected geometrically (ADR 0009), and rendering them is
most of the simulation's cost.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('offroad_description')
    pose = ['x', 'y', 'z', 'roll', 'pitch', 'yaw']
    extra_sensors = LaunchConfiguration('extra_sensors')

    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value='0.0') for name in pose],
        DeclareLaunchArgument(
            'extra_sensors', default_value='false',
            description='Add the lidar and the RGB-D camera'),
        IncludeLaunchDescription(
            PathJoinSubstitution([share, 'launch', 'description.launch.py']),
            launch_arguments={
                'sim': 'true', 'use_sim_time': 'true', 'extra_sensors': extra_sensors,
            }.items(),
        ),
        Node(
            package='ros_gz_sim',
            executable='create',
            output='screen',
            arguments=[
                '-topic', 'robot_description', '-name', 'go2',
                '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                '-z', LaunchConfiguration('z'), '-R', LaunchConfiguration('roll'),
                '-P', LaunchConfiguration('pitch'), '-Y', LaunchConfiguration('yaw'),
            ],
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            output='screen',
            parameters=[{
                'config_file': PathJoinSubstitution([share, 'config', 'bridge.yaml']),
            }],
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='parameter_bridge_extra',
            output='screen',
            parameters=[{
                'config_file': PathJoinSubstitution([share, 'config', 'bridge_extra.yaml']),
            }],
            condition=IfCondition(extra_sensors),
        ),
    ])
