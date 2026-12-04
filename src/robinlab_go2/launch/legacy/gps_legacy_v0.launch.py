"""gps.launch.py - ZED-F9P rover (ublox_gps) -> NTRIP corrections from ERVA (ntrip_client).

    export NTRIP_USER=... NTRIP_PASS=...      # never write them in a file that goes to git
    ros2 launch robinlab_go2 gps.launch.py
    ros2 launch robinlab_go2 gps.launch.py rtk:=false          # GPS only, no corrections

Dependency chain:

  ublox_gps_node        opens /dev/ttyACM0, configures the F9P, subscribes /rtcm,
                        publishes /ublox_gps_node/fix, /ublox_gps_node/navpvt, /rxmrtcm
      | gate: /ublox_gps_node/navpvt is ADVERTISED (driver configured the receiver).
      |       We do not wait for a fix: indoors there is none and that is not an error.
  ntrip_client          caster -> /rtcm (rtcm_msgs) -> read by ublox_gps_node -> F9P
      | gate: /rtcm delivers messages (non-critical: without internet we warn and keep GPS running)

ntrip_client never gives up: huge reconnect_attempt_max + respawn. A WiFi drop (e.g. switching
access points) only pauses corrections; they come back alone when the network returns.
If ublox_gps_node dies, everything stops (corrections are useless without the receiver).
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import _chain as C  # noqa: E402

ARGS = {
    'ublox_params': (os.path.expanduser(
        '~/drivers_ws/src/ublox_ros2_ardusimple/ublox_gps/config/zed_f9p_rover.yaml'), 'rover yaml'),
    'rtk': ('true', 'start ntrip_client (needs NTRIP_USER / NTRIP_PASS)'),
    'host': ('icverva2.icv.gva.es', 'NTRIP caster'),
    'port': ('2101', 'NTRIP port'),
    'mountpoint': ('BORR00ESP0', 'ERVA Borriol, RTCM 3.2 multi-constellation'),
    't_gps': ('30', 'max seconds waiting for the u-blox driver'),
    't_rtcm': ('30', 'max seconds waiting for the first /rtcm message'),
}


def _build(context):
    c = {k: LaunchConfiguration(k).perform(context) for k in ARGS}
    if not os.path.isfile(c['ublox_params']):
        return [LogInfo(msg='[gps] ERROR: params file not found: ' + c['ublox_params']),
                Shutdown(reason='ublox params not found')]

    steps = [dict(name='u-blox ZED-F9P driver',
                  main=Node(package='ublox_gps', executable='ublox_gps_node', name='ublox_gps_node',
                            output='screen', parameters=[c['ublox_params']]),
                  gate=C.gate(C.topic_exists('/ublox_gps_node/navpvt', c['t_gps'])))]

    pre = []
    if c['rtk'].lower() in ('true', '1', 'yes'):
        user, pwd = os.environ.get('NTRIP_USER', ''), os.environ.get('NTRIP_PASS', '')
        if not user or not pwd:
            return [LogInfo(msg='[gps] ERROR: export NTRIP_USER and NTRIP_PASS first (or use rtk:=false).'),
                    Shutdown(reason='missing NTRIP credentials')]
        steps.append(dict(
            name='NTRIP corrections', critical=False, watch=False,   # respawn handles its exits
            main=Node(package='ntrip_client', executable='ntrip_ros.py', name='ntrip_client', output='screen',
                      respawn=True, respawn_delay=5.0,               # also covers "no network at start"
                      parameters=[{
                          'host': c['host'], 'port': int(c['port']), 'mountpoint': c['mountpoint'],
                          'ntrip_version': 'Ntrip/2.0', 'authenticate': True,
                          'username': user, 'password': pwd, 'ssl': False,
                          'rtcm_message_package': 'rtcm_msgs',       # ublox_gps expects rtcm_msgs
                          'rtcm_frame_id': 'odom',
                          'reconnect_attempt_max': 1000000, 'reconnect_attempt_wait_seconds': 5,
                          'rtcm_timeout_seconds': 4}]),
            gate=C.gate(C.topic_has_data('/rtcm', c['t_rtcm']))))
    else:
        pre.append(LogInfo(msg='[gps] rtk:=false -> GPS only, no corrections.'))

    return pre + C.chain('gps', steps, 1.0,
                         'ready. Check RTK with: ros2 topic echo /ublox_gps_node/navpvt --field flags2')


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in ARGS.items()]
        + C.dds_env() + [OpaqueFunction(function=_build)])
