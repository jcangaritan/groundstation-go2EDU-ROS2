"""lidar.launch.py - Livox MID-360 -> gravity alignment -> FAST-LIO2 (rviz off).

    ros2 launch robinlab_go2 lidar.launch.py
    ros2 launch robinlab_go2 lidar.launch.py t_fastlio:=90 fastlio_args:="config_file:=mid360.yaml"
    ros2 launch robinlab_go2 lidar.launch.py fastlio:=false      # capture only: Livox + gravity, LIO offline

Dependency chain (each arrow = "starts only when the previous one is proven ready"):

  Livox driver          publishes /livox/imu and /livox/lidar
      | gate: BOTH topics deliver messages
  gravity_alignment     reads /livox/imu (robot STILL), publishes static TF gravity_world -> camera_init
      | gate: that TF exists
  FAST-LIO2             reads /livox/lidar + /livox/imu, publishes /Odometry, /path, TF camera_init -> body
      | gate: /Odometry delivers messages
  ready

Keep the robot standing and STILL until '[lidar] ready': gravity alignment averages the
accelerometer and FAST-LIO initialises its IMU state during its first scans.
If any of the three processes dies later, the whole launch stops (FAST-LIO is useless without the Livox).
"""
import os
import shlex
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import _chain as C  # noqa: E402

ARGS = {
    'livox_launch': ('msg_MID360_launch.py', 'launch file inside livox_ros_driver2'),
    'imu_topic': ('/livox/imu', 'Livox IMU topic'),
    'lidar_topic': ('/livox/lidar', 'Livox point cloud topic'),
    'gravity_pkg': ('robinlab_tools', 'package that contains gravity_alignment'),
    'fastlio': ('true', 'false: stop after gravity alignment (raw capture, run the LIO offline)'),
    'fastlio_args': ('', 'extra arguments for fast_lio mapping.launch.py (rviz:=false is always added)'),
    'odom_topic': ('/Odometry', 'FAST-LIO odometry topic'),
    't_livox': ('30', 'max seconds waiting for the Livox'),
    't_gravity': ('30', 'max seconds waiting for the gravity TF'),
    't_fastlio': ('60', 'max seconds waiting for FAST-LIO'),
    'settle': ('1.0', 'pause after each step is ready (s)'),
}


def _build(context):
    c = {k: LaunchConfiguration(k).perform(context) for k in ARGS}
    steps = [
        dict(name='Livox MID-360',
             main=ExecuteProcess(cmd=['ros2', 'launch', 'livox_ros_driver2', c['livox_launch']],
                                 name='livox', output='screen', emulate_tty=True, sigterm_timeout='10'),
             gate=C.gate(C.topic_has_data(c['imu_topic'], c['t_livox']),
                         C.topic_has_data(c['lidar_topic'], c['t_livox']))),
        dict(name='gravity alignment',
             main=Node(package=c['gravity_pkg'], executable='gravity_alignment', output='screen',
                       parameters=[{'imu_topic': c['imu_topic'],
                                    'parent_frame': 'gravity_world', 'child_frame': 'camera_init'}]),
             gate=C.gate(C.tf_exists('gravity_world', 'camera_init', c['t_gravity']))),
        dict(name='FAST-LIO2',
             main=ExecuteProcess(cmd=['ros2', 'launch', 'fast_lio', 'mapping.launch.py', 'rviz:=false']
                                 + shlex.split(c['fastlio_args']),
                                 name='fastlio', output='screen', emulate_tty=True, sigterm_timeout='10'),
             gate=C.gate(C.topic_has_data(c['odom_topic'], c['t_fastlio']))),
    ]
    if c['fastlio'].lower() in ('false', '0', 'no'):
        steps = steps[:2]
        done = 'ready: Livox + gravity TF are up (FAST-LIO not started). You can move now.'
    else:
        done = 'ready: /Odometry is publishing. You can move now.'
    return ([LogInfo(msg='[lidar] Keep the robot standing and STILL until "[lidar] ready".')]
            + C.chain('lidar', steps, c['settle'], done))


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in ARGS.items()]
        + C.dds_env() + [OpaqueFunction(function=_build)])
