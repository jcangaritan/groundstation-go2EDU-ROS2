"""cruise.launch.py - cmd_vel_bridge (/cmd_vel -> Unitree Sport) -> cruise_teleop (A start / B stop).

    ros2 launch robinlab_go2 cruise.launch.py
    ros2 launch robinlab_go2 cruise.launch.py cruise_vel:=0.4

Dependency chain:

  cmd_vel_bridge        subscribes /cmd_vel, the ONLY node that talks to the Sport API
      | gate: node /cmd_vel_bridge is listed  AND  /wirelesscontroller delivers messages
      |       (no remote control data -> A/B can never work -> do not start the teleop)
  cruise_teleop         reads /wirelesscontroller, publishes /cmd_vel
      | gate: node /cruise_teleop_node is listed
  ready

Safety: the teleop is always started last (it is what makes the robot move), and if either node
dies, both are stopped. Press B (stop) BEFORE Ctrl+C.
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import _chain as C  # noqa: E402

ARGS = {
    'wireless_topic': ('/wirelesscontroller', 'Go2 remote control topic'),
    'cmd_vel_topic': ('/cmd_vel', 'velocity command topic'),
    'cruise_vel': ('0.6', 'cruise speed (m/s)'),
    't_node': ('20', 'max seconds waiting for each node / the remote control'),
}


def _build(context):
    c = {k: LaunchConfiguration(k).perform(context) for k in ARGS}
    steps = [
        dict(name='cmd_vel_bridge',
             main=Node(package='robinlab_go2', executable='cmd_vel_bridge', output='screen',
                       parameters=[{'cmd_vel_topic': c['cmd_vel_topic']}]),
             gate=C.gate(C.node_exists('/cmd_vel_bridge', c['t_node']),
                         C.topic_has_data(c['wireless_topic'], c['t_node']))),
        dict(name='cruise_teleop',
             main=Node(package='robinlab_go2', executable='cruise_teleop', output='screen',
                       parameters=[{'wireless_topic': c['wireless_topic'],
                                    'cmd_vel_topic': c['cmd_vel_topic'],
                                    'cruise_vel': float(c['cruise_vel'])}]),
             gate=C.gate(C.node_exists('/cruise_teleop_node', c['t_node']))),
    ]
    return C.chain('cruise', steps, 0.5, 'ready: A = start cruise, B = stop.')


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in ARGS.items()]
        + C.dds_env() + [OpaqueFunction(function=_build)])
