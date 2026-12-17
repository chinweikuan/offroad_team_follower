"""Generate a terrain world, start Gazebo headless, and spawn the robot on the terrain.

    ros2 launch offroad_worlds world.launch.py                      # real terrain
    ros2 launch offroad_worlds world.launch.py terrain:=synthetic seed:=3
    ros2 launch offroad_worlds world.launch.py extra_sensors:=true  # also lidar, RGB-D
    ros2 launch offroad_worlds world.launch.py lockstep:=true       # paused, 5 ms steps

The origin is on the trail for real terrain, and at height 0 for both kinds. The robot
starts at (x, y) facing yaw, tilted to lie flat on the ground (spawn_pose.py).
"""

from pathlib import Path

from launch import LaunchDescription
from ament_index_python.packages import get_package_prefix
from launch.actions import (
    AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess,
    IncludeLaunchDescription, OpaqueFunction, TimerAction,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

from offroad_worlds.dem import DEFAULT
from offroad_worlds.generate import make_terrain
from offroad_worlds.spawn_pose import aligned_pose
from offroad_worlds.terrain import TerrainSpec
from offroad_worlds.world import write_world_once


def launch_setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    name = arg('terrain')
    terrain = make_terrain(name, float(arg('cell')), int(arg('seed')))
    tile_size = float(arg('tile_size')) or None
    label = f'synthetic_seed{arg("seed")}' if name == 'synthetic' else name
    real_time_factor = float(arg('real_time_factor'))
    # Lockstep (ADR 0024): Gazebo starts paused and a coordinator steps it; its steps
    # are 5 ms, ten to a 0.05 s step, and nothing caps the speed.
    lockstep = arg('lockstep').lower() == 'true'
    step_size = 0.005 if lockstep else 0.004
    if lockstep:
        real_time_factor = 0.0
    # Named by all it depends on, written once (ADR 0024): episodes run in parallel.
    out_dir = Path('/tmp') / (f'offroad_world_{label}_cell{terrain.cell}_tile{tile_size}'
                              f'_rtf{real_time_factor:g}_step{step_size:g}')
    sdf = write_world_once(terrain, out_dir, tile_size, real_time_factor, step_size)
    x, y, yaw = float(arg('x')), float(arg('y')), float(arg('yaw'))
    z, roll, pitch = aligned_pose(terrain, x, y, yaw)
    pose = {'x': x, 'y': y, 'z': z, 'roll': roll, 'pitch': pitch, 'yaw': yaw}
    spawn_args = {k: f'{v:.4f}' for k, v in pose.items()}
    spawn_args['extra_sensors'] = arg('extra_sensors')

    return [
        # The robot's SwerveDrive plugin (offroad_description, ADR 0020), also where the
        # workspace's environment hooks were not sourced, as in other packages' tests.
        AppendEnvironmentVariable(
            'GZ_SIM_SYSTEM_PLUGIN_PATH',
            str(Path(get_package_prefix('offroad_description')) / 'lib')),
        ExecuteProcess(
            cmd=['gz', 'sim', '-s', *([] if lockstep else ['-r']), '--headless-rendering',
                 str(sdf)],
            output='screen'),
        TimerAction(period=5.0, actions=[IncludeLaunchDescription(
            PathJoinSubstitution(
                [FindPackageShare('offroad_description'), 'launch', 'spawn.launch.py']),
            launch_arguments=spawn_args.items(),
            condition=IfCondition(LaunchConfiguration('robot')),
        )]),
    ]


def generate_launch_description():
    defaults = TerrainSpec()
    return LaunchDescription([
        DeclareLaunchArgument('terrain', default_value=DEFAULT,
                              description='DEM name under data/, or synthetic'),
        DeclareLaunchArgument('seed', default_value=str(defaults.seed),
                              description='synthetic terrain only'),
        DeclareLaunchArgument('cell', default_value=str(defaults.cell),
                              description='mesh spacing, m'),
        DeclareLaunchArgument('tile_size', default_value='10.0',
                              description='visual tile side, m; 0 for one visual mesh'),
        DeclareLaunchArgument('real_time_factor', default_value='1.0',
                              description='1 caps at real time, 0 runs unthrottled'),
        DeclareLaunchArgument('lockstep', default_value='false',
                              description='start paused for a coordinator to step (ADR 0024)'),
        DeclareLaunchArgument('robot', default_value='true'),
        DeclareLaunchArgument('extra_sensors', default_value='false',
                              description='also the lidar and the RGB-D camera'),
        DeclareLaunchArgument('x', default_value='0.0', description='robot start, m'),
        DeclareLaunchArgument('y', default_value='0.0', description='robot start, m'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='robot heading, rad'),
        OpaqueFunction(function=launch_setup),
    ])
