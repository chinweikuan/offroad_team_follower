"""Generate a terrain world, start Gazebo headless, and spawn the robot at (0, 0).

    ros2 launch offroad_worlds world.launch.py seed:=0
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

from offroad_worlds.terrain import TerrainSpec
from offroad_worlds.world import write_world


def launch_setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    spec = TerrainSpec(seed=int(arg('seed')), cell=float(arg('cell')))
    tile_size = float(arg('tile_size')) or None
    out_dir = Path('/tmp') / f'offroad_world_seed{spec.seed}_cell{spec.cell}'
    files = write_world(spec, out_dir, tile_size, float(arg('real_time_factor')))

    return [
        ExecuteProcess(
            cmd=['gz', 'sim', '-s', '-r', '--headless-rendering', str(files.sdf)],
            output='screen'),
        # The terrain is at height 0 at the origin; base_footprint is the model origin.
        TimerAction(period=5.0, actions=[IncludeLaunchDescription(
            PathJoinSubstitution(
                [FindPackageShare('offroad_description'), 'launch', 'spawn.launch.py']),
            launch_arguments={'z': '0.05'}.items(),
            condition=IfCondition(LaunchConfiguration('robot')),
        )]),
    ]


def generate_launch_description():
    defaults = TerrainSpec()
    return LaunchDescription([
        DeclareLaunchArgument('seed', default_value=str(defaults.seed)),
        DeclareLaunchArgument('cell', default_value=str(defaults.cell),
                              description='mesh spacing, m'),
        DeclareLaunchArgument('tile_size', default_value='10.0',
                              description='visual tile side, m; 0 for one visual mesh'),
        DeclareLaunchArgument('real_time_factor', default_value='1.0',
                              description='1 caps at real time, 0 runs unthrottled'),
        DeclareLaunchArgument('robot', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])
