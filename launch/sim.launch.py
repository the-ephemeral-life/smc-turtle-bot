"""Gazebo Harmonic simulation of SMC trajectory tracking.

Examples
--------
ros2 launch smc_turtlebot sim.launch.py
ros2 launch smc_turtlebot sim.launch.py trajectory:=figure8 world:=empty
ros2 launch smc_turtlebot sim.launch.py x:=-1 y:=-1 yaw:=0.8 goal_x:=4 goal_y:=2 trajectory:=line
ros2 launch smc_turtlebot sim.launch.py world:=random n_obstacles:=10 world_seed:=3 trajectory:=random
"""

import math
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction, LogInfo)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ARGS = {
    'world': ('obstacles', 'empty | obstacles | random_example | random | path to .sdf'),
    'x': ('0.0', 'spawn x [m] (world frame)'),
    'y': ('0.0', 'spawn y [m]'),
    'yaw': ('0.0', 'spawn yaw [rad]'),
    'trajectory': ('random', 'line | sine | random | waypoints | circle | figure8'),
    'goal_x': ('4.0', 'goal x [m] (world frame)'),
    'goal_y': ('1.5', 'goal y [m]'),
    'goal_yaw': ('nan', 'final yaw [rad] or nan'),
    'v_ref': ('0.15', 'reference cruise speed [m/s]'),
    'traj_seed': ('-1', 'seed of the random trajectory (-1 = random)'),
    'laps': ('1', 'laps for circle / figure8 (0 = forever)'),
    'avoidance': ('true', 'enable LiDAR obstacle avoidance'),
    'n_obstacles': ('8', 'number of obstacles for world:=random'),
    'world_seed': ('-1', 'seed for world:=random (-1 = random)'),
    'gui': ('true', 'show the Gazebo GUI'),
    'rviz': ('true', 'start RViz'),
    'controller': ('true', 'start the SMC tracker'),
    'log_csv': ('', 'CSV log file for the tracker (empty = off)'),
    'params_file': ('', 'override the tracker parameter file'),
}


def _check_start_goal(world_path, start, goal, robot_radius=0.105):
    """Warn if the spawn pose or the goal lies inside / too close to an obstacle."""
    from smc_turtlebot.plot_log import load_world_obstacles
    msgs = []
    try:
        obstacles = load_world_obstacles(world_path)
    except Exception:  # noqa: BLE001 - unparsable world: skip the check
        return msgs
    for name, (px, py) in (('spawn pose', start), ('goal', goal)):
        for o in obstacles:
            if o[0] == 'cyl':
                gap = math.hypot(px - o[1], py - o[2]) - o[3]
            else:
                _, ox, oy, sx, sy, yaw = o
                c, s = math.cos(yaw), math.sin(yaw)
                lx = abs(c * (px - ox) + s * (py - oy)) - sx / 2
                ly = abs(-s * (px - ox) + c * (py - oy)) - sy / 2
                gap = math.hypot(max(lx, 0.0), max(ly, 0.0)) if max(lx, ly) > 0 else -1.0
            if gap < robot_radius + 0.05:
                msgs.append(LogInfo(msg='WARNING: %s (%.2f, %.2f) is inside or touching an '
                                        'obstacle at (%.2f, %.2f) - choose another one'
                                        % (name, px, py, o[1], o[2])))
                break
    return msgs


def _launch_setup(context):
    pkg = get_package_share_directory('smc_turtlebot')
    cfg = {k: LaunchConfiguration(k).perform(context) for k in ARGS}
    x, y, yaw = float(cfg['x']), float(cfg['y']), float(cfg['yaw'])
    gx, gy = float(cfg['goal_x']), float(cfg['goal_y'])
    truthy = ('true', '1', 'yes')

    # ---------------- world ----------------
    world = cfg['world']
    actions = []
    if world == 'random':
        from smc_turtlebot.world_gen import random_world_sdf
        seed = int(cfg['world_seed'])
        sdf, obs = random_world_sdf(int(cfg['n_obstacles']), (x, y), (gx, gy),
                                    None if seed < 0 else seed)
        fd, world_path = tempfile.mkstemp(prefix='smc_random_', suffix='.sdf')
        with os.fdopen(fd, 'w') as f:
            f.write(sdf)
        actions.append(LogInfo(msg='Random world with %d obstacles: %s'
                               % (len(obs), world_path)))
    elif os.path.isfile(os.path.join(pkg, 'worlds', world + '.sdf')):
        world_path = os.path.join(pkg, 'worlds', world + '.sdf')
    else:
        world_path = os.path.abspath(os.path.expanduser(world))

    actions += _check_start_goal(world_path, (x, y), (gx, gy))

    gz_args = '-r -v 2 ' + world_path
    if cfg['gui'].lower() not in truthy:
        gz_args = '-s --headless-rendering ' + gz_args
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items()))

    # ---------------- robot ----------------
    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(pkg, 'urdf', 'smc_burger.urdf.xacro')]),
        value_type=str)
    actions.append(Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen'))
    actions.append(Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-topic', 'robot_description', '-name', 'smc_burger',
                   '-x', str(x), '-y', str(y), '-z', '0.01', '-Y', str(yaw)]))
    actions.append(Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        parameters=[{'config_file': os.path.join(pkg, 'config', 'bridge.yaml'),
                     'use_sim_time': True}]))
    # world -> odom: Gazebo's DiffDrive odometry starts at the spawn pose
    actions.append(Node(
        package='tf2_ros', executable='static_transform_publisher',
        arguments=['--x', str(x), '--y', str(y), '--yaw', str(yaw),
                   '--frame-id', 'world', '--child-frame-id', 'odom'],
        parameters=[{'use_sim_time': True}]))

    # ---------------- controller ----------------
    if cfg['controller'].lower() in truthy:
        params_file = cfg['params_file'] or os.path.join(pkg, 'config', 'sim.yaml')
        overrides = {
            'use_sim_time': True,
            'trajectory.type': cfg['trajectory'],
            'trajectory.goal_x': gx,
            'trajectory.goal_y': gy,
            'trajectory.v_ref': float(cfg['v_ref']),
            'trajectory.random_seed': int(cfg['traj_seed']),
            'trajectory.laps': int(cfg['laps']),
            'goal.yaw': float(cfg['goal_yaw']) if cfg['goal_yaw'] != 'nan' else math.nan,
            'avoidance.enabled': cfg['avoidance'].lower() in truthy,
            'odom_origin.x': x,
            'odom_origin.y': y,
            'odom_origin.yaw': yaw,
            'log_csv': cfg['log_csv'],
        }
        actions.append(TimerAction(period=3.0, actions=[Node(
            package='smc_turtlebot', executable='smc_tracker', name='smc_tracker',
            output='screen', parameters=[params_file, overrides])]))

    if cfg['rviz'].lower() in truthy:
        actions.append(Node(
            package='rviz2', executable='rviz2', output='log',
            arguments=['-d', os.path.join(pkg, 'rviz', 'smc.rviz')],
            parameters=[{'use_sim_time': True}]))
    return actions


def generate_launch_description():
    decl = [DeclareLaunchArgument(k, default_value=v, description=d)
            for k, (v, d) in ARGS.items()]
    return LaunchDescription(decl + [OpaqueFunction(function=_launch_setup)])
