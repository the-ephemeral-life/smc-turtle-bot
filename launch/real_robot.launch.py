"""SMC trajectory tracking on a real TurtleBot3.

On the robot (SBC):   ros2 launch turtlebot3_bringup robot.launch.py
On the remote PC:     ros2 launch smc_turtlebot real_robot.launch.py trajectory:=line goal_x:=1.5
Then start motion:    ros2 topic pub --once /smc/enable std_msgs/msg/Bool "data: true"
Stop at any time:     ros2 topic pub --once /smc/enable std_msgs/msg/Bool "data: false"

Goal / waypoints are expressed in the odom frame, i.e. relative to where the
robot was when turtlebot3_bringup was started.
"""

import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGS = {
    'trajectory': ('line', 'line | sine | random | waypoints | circle | figure8'),
    'goal_x': ('1.5', 'goal x [m] in the odom frame'),
    'goal_y': ('0.0', 'goal y [m] in the odom frame'),
    'goal_yaw': ('nan', 'final yaw [rad] or nan'),
    'v_ref': ('0.10', 'reference cruise speed [m/s]'),
    'traj_seed': ('-1', 'seed of the random trajectory'),
    'avoidance': ('true', 'enable LiDAR obstacle avoidance'),
    'auto_start': ('false', 'start moving without waiting for /smc/enable'),
    'cmd_vel_stamped': ('auto', 'auto | true | false'),
    'rviz': ('false', 'start RViz on this machine'),
    'params_file': ('', 'override the tracker parameter file'),
}


def _launch_setup(context):
    pkg = get_package_share_directory('smc_turtlebot')
    cfg = {k: LaunchConfiguration(k).perform(context) for k in ARGS}
    truthy = ('true', '1', 'yes')
    params_file = cfg['params_file'] or os.path.join(pkg, 'config', 'real_robot.yaml')
    overrides = {
        'trajectory.type': cfg['trajectory'],
        'trajectory.goal_x': float(cfg['goal_x']),
        'trajectory.goal_y': float(cfg['goal_y']),
        'trajectory.v_ref': float(cfg['v_ref']),
        'trajectory.random_seed': int(cfg['traj_seed']),
        'goal.yaw': float(cfg['goal_yaw']) if cfg['goal_yaw'] != 'nan' else math.nan,
        'avoidance.enabled': cfg['avoidance'].lower() in truthy,
        'auto_start': cfg['auto_start'].lower() in truthy,
        'cmd_vel_stamped': cfg['cmd_vel_stamped'],
    }
    actions = [Node(package='smc_turtlebot', executable='smc_tracker',
                    name='smc_tracker', output='screen',
                    parameters=[params_file, overrides])]
    if cfg['rviz'].lower() in truthy:
        actions.append(Node(package='rviz2', executable='rviz2', output='log',
                            arguments=['-d', os.path.join(pkg, 'rviz', 'smc_real.rviz')]))
    return actions


def generate_launch_description():
    decl = [DeclareLaunchArgument(k, default_value=v, description=d)
            for k, (v, d) in ARGS.items()]
    return LaunchDescription(decl + [OpaqueFunction(function=_launch_setup)])
