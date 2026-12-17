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
teacher_mppi; phase 2.e), on the baseline's (baseline_rpp, baseline_mppi; phase 2.d), or
Policy 1, the network in the checkpoint `model` (student; ADR 0023, phase 3): it decides
as the rule program does, and the baseline's RPP controller, on the map from point
clouds, drives. With oracle:=true and teacher_shadow:=true the student node passes on
the shadow teacher's decisions instead, through the same conversion (ADR 0023's
interface check).

lockstep:=true (ADR 0024) starts Gazebo paused and the lockstep coordinator
(offroad_lockstep), which steps it 0.05 s at a time and ticks the nodes, each of which
works on the ticks instead of its timer; the rule program's methods and the student.
The student with oracle:=true is not repeatable in lockstep: it reads the shadow
teacher's decision of the same stage, which may come before or after its own.

teacher_shadow:=true runs the teacher in shadow mode beside any method (ADR 0018): its
rule program and RPP controller in the teacher namespace, on true inputs and the terrain
map from the DEM, with its command on /teacher/cmd_vel, recorded but not sent. DAgger's
labels come from it (phase 3).
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable,
)
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from offroad_team.episode import make_episode
from offroad_team.trail import Trail
from offroad_worlds.dem import DEFAULT, DemTerrain

TEACHER_MAP = '/teacher/terrain/grid_map'
METHODS = ('none', 'forward', 'trail', 'rules_rpp', 'rules_mppi', 'teacher_rpp',
           'teacher_mppi', 'baseline_rpp', 'baseline_mppi', 'student')
ML_PYTHON = '/opt/ml/bin/python'  # PyTorch's environment in the container (phase 0.4)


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

    def rule_program(inputs, controller, grid_map_topic, namespace='',
                     cmd_vel_topic='/cmd_vel_raw'):
        return [
            Node(package='offroad_follower', executable='follower', output='screen',
                 namespace=namespace,
                 parameters=[{'use_sim_time': True, 'terrain': terrain, 'inputs': inputs,
                              'memory_time': float(arg('memory_time')),
                              'smooth_route': float(arg('smooth_route'))
                              if inputs == 'baseline' else 0.0}]),
            include('offroad_control', 'controller.launch.py', {
                'controller': controller, 'grid_map_topic': grid_map_topic,
                'namespace': namespace, 'cmd_vel_topic': cmd_vel_topic}),
        ]

    # rules_*: the rule program on true inputs, its costmap on the map from point clouds
    # (phase 2.c); teacher_*: the same on the terrain map from the DEM (phase 2.e);
    # baseline_*: on the baseline's inputs (phase 2.d, offroad_follower.baseline),
    # remembering people memory_time s.
    for prefix, inputs, grid_map_topic in (
            ('rules', 'truth', '/terrain/grid_map'),
            ('teacher', 'truth', TEACHER_MAP),
            ('baseline', 'baseline', '/terrain/grid_map')):
        for controller in ('rpp', 'mppi'):
            methods[f'{prefix}_{controller}'] = rule_program(inputs, controller, grid_map_topic)
    oracle = arg('oracle').lower() == 'true'
    if method == 'student':
        if oracle and arg('teacher_shadow').lower() != 'true':
            raise ValueError('oracle:=true passes on the shadow teacher: teacher_shadow:=true')
        if not oracle and not arg('model'):
            raise ValueError('method student needs model:=<checkpoint .pt>')
    # The student decides; the baseline's controller, on the map from point clouds, drives.
    methods['student'] = [
        Node(package='offroad_learning', executable='student', output='screen',
             prefix=ML_PYTHON, parameters=[{'use_sim_time': True, 'model': arg('model'),
                                            'oracle': oracle,
                                            # EXPERIMENT (2026-12-15): other conversions
                                            'oracle_on_own_path':
                                                arg('oracle_on_own_path') == 'true',
                                            'oracle_route': arg('oracle_route') == 'true'}]),
        include('offroad_control', 'controller.launch.py', {
            'controller': 'rpp', 'grid_map_topic': '/terrain/grid_map', 'namespace': '',
            'cmd_vel_topic': '/cmd_vel_raw'})]
    shadow = arg('teacher_shadow').lower() == 'true'
    teacher = []
    if method.startswith('teacher_') or shadow:
        teacher.append(include('offroad_terrain', 'teacher_terrain_map.launch.py',
                               {'terrain': terrain}))
    if shadow:
        teacher += rule_program('truth', 'rpp', TEACHER_MAP, namespace='teacher',
                                cmd_vel_topic='/teacher/cmd_vel')
    lockstep = arg('lockstep').lower() == 'true'
    # The perception's delay in lockstep (ADR 0024): the terrain map and the detections
    # come this late; the detector works every 0.1 s, so a multiple of it.
    delay = float(arg('perception_delay'))
    delay_steps = round(delay / 0.1)
    if lockstep and abs(delay_steps * 0.1 - delay) > 1e-9:
        raise ValueError(f'perception_delay {delay}: a multiple of 0.1 s')
    coordinator = []
    if lockstep:
        coordinator = [Node(
            package='offroad_lockstep', executable='coordinator', output='screen',
            parameters=[{'use_sim_time': True, 'world': 'terrain',
                         **lockstep_participants(method, shadow)}])]
    return [
        # Every node below reads it (offroad_lockstep.participant); a launch-wide
        # SetParameter replaced other nodes' parameters, the team's seed among them.
        *([SetEnvironmentVariable('OFFROAD_LOCKSTEP', 'true')] if lockstep else []),
        include('offroad_worlds', 'world.launch.py', {
            'terrain': terrain, 'real_time_factor': arg('real_time_factor'),
            'lockstep': arg('lockstep'),
            'x': f'{start.x:.4f}', 'y': f'{start.y:.4f}', 'yaw': f'{start.yaw:.5f}'}),
        include('offroad_terrain', 'terrain_map.launch.py', {'lockstep_delay': delay}),
        include('offroad_perception', 'people_detector.launch.py', {
            'terrain': terrain, 'delay_steps': delay_steps if lockstep else 0}),
        include('offroad_observation', 'observation.launch.py', {'lockstep': arg('lockstep')}),
        include('offroad_team', 'team.launch.py', {
            'scenario': scenario, 'seed': seed, 'wait_for_start': 'true'}),
        include('offroad_safety', 'safety_filter.launch.py', {}),
        *methods[method],
        *teacher,
        include('offroad_observation', 'recorder.launch.py', {
            'output_dir': arg('output_dir'), 'episode': name}),
        # The rule program's controller takes seconds to activate (offroad_control).
        Node(package='offroad_episode', executable='episode_monitor', output='screen',
             parameters=[{'use_sim_time': True, 'terrain': terrain,
                          'require_command': method.startswith(
                              ('rules_', 'teacher_', 'baseline_', 'student')),
                          'require_teacher_command': shadow}]),
        *coordinator,
    ]


def lockstep_participants(method: str, shadow: bool) -> dict:
    """The coordinator's participants and needs_step (offroad_lockstep) for a method."""
    if not method.startswith(('rules_', 'teacher_', 'baseline_', 'student')):
        raise ValueError(f'lockstep: method {method} is not supported')
    entries = ['perception=/terrain_map_node', 'people=/team', 'move_people=/team',
               'detect=/people_detector', 'obs_costmap=/observation_costmap/observation_costmap_tick',
               'observe=/observation_builder', 'filter=/safety_filter',
               'record=/episode_recorder', 'monitor=/episode_monitor',
               'decide=/student' if method == 'student' else 'decide=/follower',
               'control=/sim_time_controller']
    needs_step = ['/sim_time_controller', '/observation_costmap/observation_costmap_tick']
    if method.startswith('teacher_') or shadow:
        entries.append('teacher_map=/teacher_terrain_map_node')
    if shadow:
        entries += ['decide=/teacher/follower', 'control=/teacher/sim_time_controller']
        needs_step.append('/teacher/sim_time_controller')
    return {'participants': entries, 'needs_step': needs_step}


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
        DeclareLaunchArgument('model', default_value='',
                              description="method student: the policy's checkpoint (.pt)"),
        DeclareLaunchArgument('oracle_on_own_path', default_value='false'),
        DeclareLaunchArgument('oracle_route', default_value='false'),
        DeclareLaunchArgument('smooth_route', default_value='0.0'),
        DeclareLaunchArgument('oracle', default_value='false',
                              description="method student: pass on the shadow teacher's "
                                          'decisions instead of the network'),
        DeclareLaunchArgument('teacher_shadow', default_value='false',
                              description='true runs the teacher in shadow mode'),
        DeclareLaunchArgument('real_time_factor', default_value='0',
                              description='0 runs as fast as it can'),
        DeclareLaunchArgument('lockstep', default_value='false',
                              description='step Gazebo with the lockstep coordinator (ADR 0024)'),
        DeclareLaunchArgument('perception_delay', default_value='0.1',
                              description="lockstep: the perception's delay, s"),
        OpaqueFunction(function=launch_setup),
    ])
