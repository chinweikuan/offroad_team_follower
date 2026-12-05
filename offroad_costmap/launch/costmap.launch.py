"""Start a Nav2 costmap with the terrain layer, and activate it.

    ros2 launch offroad_costmap costmap.launch.py

It reads /terrain/grid_map (offroad_terrain's terrain_map.launch.py) and publishes
/costmap/costmap (OccupancyGrid, for RViz) and /costmap/costmap_raw (Nav2 cost values).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    config = PathJoinSubstitution([FindPackageShare('offroad_costmap'), 'config', 'costmap.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(
            package='nav2_costmap_2d', executable='nav2_costmap_2d', name='costmap',
            namespace='costmap', output='screen',
            parameters=[config, {'use_sim_time': use_sim_time}]),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_costmap', output='screen',
            # The standalone costmap node does not keep a bond with its manager.
            parameters=[{'use_sim_time': use_sim_time, 'autostart': True, 'bond_timeout': 0.0,
                         'node_names': ['costmap/costmap']}]),
    ])
