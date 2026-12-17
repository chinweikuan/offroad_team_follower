"""Start the terrain-only costmap and the observation builder.

    ros2 launch offroad_observation observation.launch.py

Needs the terrain map (offroad_terrain), the people detector (offroad_perception) and
/team/ground_truth. Publishes /observation (offroad_msgs/Observation).

With lockstep:=true (ADR 0024) the costmap is offroad_costmap's observation_costmap_node,
which the lockstep coordinator ticks, in place of Nav2's node and its lifecycle manager.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    config = PathJoinSubstitution(
        [FindPackageShare('offroad_observation'), 'config', 'observation.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('lockstep', default_value='false'),
        Node(
            package='nav2_costmap_2d', executable='nav2_costmap_2d',
            name='observation_costmap', namespace='observation_costmap', output='screen',
            parameters=[config, {'use_sim_time': use_sim_time}],
            condition=UnlessCondition(LaunchConfiguration('lockstep'))),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_observation', output='screen',
            # The standalone costmap node does not keep a bond with its manager.
            parameters=[{'use_sim_time': use_sim_time, 'autostart': True, 'bond_timeout': 0.0,
                         'node_names': ['observation_costmap/observation_costmap']}],
            condition=UnlessCondition(LaunchConfiguration('lockstep'))),
        Node(
            package='offroad_costmap', executable='observation_costmap_node', output='screen',
            parameters=[config, {'use_sim_time': use_sim_time, 'lockstep': True}],
            condition=IfCondition(LaunchConfiguration('lockstep'))),
        Node(
            package='offroad_observation', executable='observation_builder', output='screen',
            parameters=[config, {'use_sim_time': use_sim_time}]),
    ])
