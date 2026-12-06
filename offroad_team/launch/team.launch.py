"""Start the team script (ADR 0012), with the people's cylinders in Gazebo.

    ros2 launch offroad_team team.launch.py scenario:=S4 seed:=100000
    ros2 launch offroad_team team.launch.py gazebo:=false   # without a simulator

The world must already run; the node logs where the robot should start for this
scenario and seed.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('offroad_team'), 'config', 'team.yaml'])
    world = LaunchConfiguration('world')
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='S1', description='S1 to S8'),
        DeclareLaunchArgument('seed', default_value='100000',
                              description='training 0 to 9999, testing 100000 and up'),
        DeclareLaunchArgument('gazebo', default_value='true',
                              description='spawn and move cylinders in Gazebo'),
        DeclareLaunchArgument('world', default_value='terrain',
                              description="the Gazebo world's name"),
        DeclareLaunchArgument('wait_for_start', default_value='false',
                              description='stand still until the episode monitor starts'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(
            package='offroad_team',
            executable='team',
            output='screen',
            parameters=[config, {
                'scenario': LaunchConfiguration('scenario'),
                'seed': LaunchConfiguration('seed'),
                'gazebo': LaunchConfiguration('gazebo'),
                'world': world,
                'wait_for_start': LaunchConfiguration('wait_for_start'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }],
        ),
        # Gazebo's services for creating and moving entities.
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='team_bridge',
            output='screen',
            condition=IfCondition(LaunchConfiguration('gazebo')),
            arguments=[
                ['/world/', world, '/create@ros_gz_interfaces/srv/SpawnEntity'],
                ['/world/', world, '/set_pose@ros_gz_interfaces/srv/SetEntityPose'],
            ],
        ),
    ])
