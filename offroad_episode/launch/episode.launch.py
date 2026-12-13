"""Everything for one episode (ADR 0013): the world with the robot at the scenario's start,
the terrain map, the detector, the observation, the team, the safety filter, the method,
the recorder and the monitor.

    ros2 launch offroad_episode episode.launch.py scenario:=S4 seed:=100000 \\
        output_dir:=/root/ws/runs/test

The episode starts once every node is ready and ends when /episode/status says so;
run_episodes stops the launch then, which makes the recorder save. method selects what
drives the robot, through the safety filter (ADR 0014): none (it stands still), forward
(straight ahead at 0.5 m/s, to check the filter), trail (along the trail's center line
at 0.6 m/s, to check the terrain), or the rule program with Nav2's RPP or MPPI
controller on true inputs but the map from point clouds (rules_rpp, rules_mppi; ADR 0018,
phase 2.c), on the teacher's, true inputs and the terrain map from the DEM (teacher_rpp,
teacher_mppi; phase 2.e), or on the baseline's (baseline_rpp, baseline_mppi; phase 2.d).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from offroad_team.episode import make_episode
from offroad_team.trail import Trail
from offroad_worlds.dem import DEFAULT, DemTerrain

METHODS = ('none', 'forward', 'trail', 'rules_rpp', 'rules_mppi', 'teacher_rpp',
           'teacher_mppi', 'baseline_rpp', 'baseline_mppi')


def include(package, name, arguments):
    return IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare(package), 'launch', name]),
        launch_arguments={k: str(v) for k, v in arguments.items()}.items())


def launch_setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    scenario, seed, terrain = arg('scenario'), int(arg('seed')), arg('terrain')
    method = arg('method')
    if method not in METHODS:
        raise ValueError(f'method {method}: expected one of {METHODS}')
    start = make_episode(Trail(DemTerrain(terrain).trail), scenario, seed).robot_start
    name = arg('episode') or f'{scenario}_{seed}'
    methods = {
        'none': [],
        'forward': [Node(package='offroad_episode', executable='forward', output='screen',
                         parameters=[{'use_sim_time': True}])],
        'trail': [Node(package='offroad_episode', executable='trail', output='screen',
                       parameters=[{'use_sim_time': True, 'terrain': terrain}])],
    }
    # rules_*: the rule program on true inputs, its costmap on the map from point clouds
    # (phase 2.c); teacher_*: the same on the terrain map from the DEM (phase 2.e);
    # baseline_*: on the baseline's inputs (phase 2.d, offroad_follower.baseline),
    # remembering people memory_time s.
    teacher_map = include('offroad_terrain', 'teacher_terrain_map.launch.py',
                          {'terrain': terrain})
    for prefix, inputs, grid_map_topic, extra in (
            ('rules', 'truth', '/terrain/grid_map', []),
            ('teacher', 'truth', '/teacher/terrain/grid_map', [teacher_map]),
            ('baseline', 'baseline', '/terrain/grid_map', [])):
        for controller in ('rpp', 'mppi'):
            methods[f'{prefix}_{controller}'] = [
                *extra,
                Node(package='offroad_follower', executable='follower', output='screen',
                     parameters=[{'use_sim_time': True, 'terrain': terrain, 'inputs': inputs,
                                  'memory_time': float(arg('memory_time'))}]),
                include('offroad_control', 'controller.launch.py',
                        {'controller': controller, 'grid_map_topic': grid_map_topic}),
            ]
    return [
        include('offroad_worlds', 'world.launch.py', {
            'terrain': terrain, 'real_time_factor': arg('real_time_factor'),
            'x': f'{start.x:.4f}', 'y': f'{start.y:.4f}', 'yaw': f'{start.yaw:.5f}'}),
        include('offroad_terrain', 'terrain_map.launch.py', {}),
        include('offroad_perception', 'people_detector.launch.py', {'terrain': terrain}),
        include('offroad_observation', 'observation.launch.py', {}),
        include('offroad_team', 'team.launch.py', {
            'scenario': scenario, 'seed': seed, 'wait_for_start': 'true'}),
        include('offroad_safety', 'safety_filter.launch.py', {}),
        *methods[method],
        include('offroad_observation', 'recorder.launch.py', {
            'output_dir': arg('output_dir'), 'episode': name}),
        # The rule program's controller takes seconds to activate (offroad_control).
        Node(package='offroad_episode', executable='episode_monitor', output='screen',
             parameters=[{'use_sim_time': True, 'terrain': terrain,
                          'require_command': method.startswith(('rules_', 'teacher_', 'baseline_'))}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='S1', description='S1 to S8'),
        DeclareLaunchArgument('seed', default_value='100000',
                              description='training 0 to 9999, testing 100000 and up'),
        DeclareLaunchArgument('method', default_value='none', description=str(METHODS)),
        DeclareLaunchArgument('terrain', default_value=DEFAULT),
        DeclareLaunchArgument('output_dir', default_value='/tmp/offroad_episodes'),
        DeclareLaunchArgument('episode', default_value='',
                              description='file name without .npz; empty for <scenario>_<seed>'),
        DeclareLaunchArgument('memory_time', default_value='30.0',
                              description='s the baseline remembers people out of sight'),
        DeclareLaunchArgument('real_time_factor', default_value='0',
                              description='0 runs as fast as it can'),
        OpaqueFunction(function=launch_setup),
    ])
