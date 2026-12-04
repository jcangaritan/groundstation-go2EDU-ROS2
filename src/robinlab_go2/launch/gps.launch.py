"""gps.launch.py - ZED-F9P rover (ublox_gps) -> NTRIP corrections from ERVA (ntrip_client).

    export NTRIP_USER=... NTRIP_PASS=...      # never write them in a file that goes to git
    ros2 launch robinlab_go2 gps.launch.py
    ros2 launch robinlab_go2 gps.launch.py rtk:=false          # GPS only, no corrections
    ros2 launch robinlab_go2 gps.launch.py fix_light:=false    # do not drive the VUI head light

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

gnss_fix_light (robinlab_tools) shows the RTK state on the Go2 head light from the start:
off = no fix / no data, blinking = RTK float, on = RTK fixed. Ctrl+C switches the light off.
"""
import os
import sys

import launch
import launch.actions
import launch.substitutions
import launch_ros.actions

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
# E402 (import not at top of file) is expected: _chain is found through the sys.path line above
import _chain as C  # noqa: E402

DEFAULT_PARAMS = os.path.expanduser(
    '~/drivers_ws/src/ublox_ros2_ardusimple/ublox_gps/config/zed_f9p_rover.yaml')

# name: (default value, description shown by --show-args)
ARGS = {
    'ublox_params': (DEFAULT_PARAMS,        'rover yaml for ublox_gps_node'),
    'rtk':          ('true',                'start ntrip_client (needs NTRIP_USER / NTRIP_PASS)'),
    'host':         ('icverva2.icv.gva.es', 'NTRIP caster (ERVA)'),
    'port':         ('2101',                'NTRIP port'),
    'mountpoint':   ('BORR00ESP0',          'Borriol station, RTCM 3.2, GPS+GLO+GAL+BDS'),
    't_gps':        ('30',                  'max seconds waiting for the u-blox driver'),
    't_rtcm':       ('30',                  'max seconds waiting for the first /rtcm message'),
    'fix_light':    ('true',                'show RTK state on the VUI head light (off/blink/on)'),
}


def _build(context):
    c = {k: launch.substitutions.LaunchConfiguration(k).perform(context) for k in ARGS}
    if not os.path.isfile(c['ublox_params']):
        return [launch.actions.LogInfo(msg='[gps] ERROR: params file not found: ' + c['ublox_params']),
                launch.actions.Shutdown(reason='ublox params not found')]

    # Step 1: the receiver driver (critical)
    steps = [dict(
        name='u-blox ZED-F9P driver',
        main=launch_ros.actions.Node(
            package='ublox_gps', executable='ublox_gps_node', name='ublox_gps_node',
            output='screen', parameters=[c['ublox_params']]),
        gate=C.gate(C.topic_exists('/ublox_gps_node/navpvt', c['t_gps'])))]

    pre = []
    if c['fix_light'].lower() in ('true', '1', 'yes'):
        # Starts right away: until NavPVT arrives the light simply stays off (= no fix).
        pre.append(launch_ros.actions.Node(
            package='robinlab_tools', executable='gnss_fix_light', name='gnss_fix_light',
            output='screen', parameters=[{'navpvt_topic': '/ublox_gps_node/navpvt'}]))
    user, pwd = os.environ.get('NTRIP_USER', ''), os.environ.get('NTRIP_PASS', '')
    rtk = c['rtk'].lower() in ('true', '1', 'yes')
    if rtk and (not user or not pwd):
        # A capture without RTK is still useful: fall back to GPS only instead of stopping.
        pre.append(launch.actions.LogInfo(
            msg='[gps] WARNING: NTRIP_USER / NTRIP_PASS not set -> GPS only, no RTK corrections.'))
        rtk = False
    if rtk:

        # Step 2: the corrections client (non-critical, restarts itself)
        steps.append(dict(
            name='NTRIP corrections', critical=False, watch=False,   # respawn handles its exits
            main=launch_ros.actions.Node(
                package='ntrip_client', executable='ntrip_ros.py', name='ntrip_client', output='screen',
                respawn=True, respawn_delay=5.0,                   # also covers "no network at start"
                parameters=[{
                    'host': c['host'], 'port': int(c['port']), 'mountpoint': c['mountpoint'],
                    'ntrip_version': 'Ntrip/2.0', 'authenticate': True,
                    'username': user, 'password': pwd, 'ssl': False,
                    'rtcm_message_package': 'rtcm_msgs',           # ublox_gps expects rtcm_msgs
                    'rtcm_frame_id': 'odom',
                    'reconnect_attempt_max': 1000000, 'reconnect_attempt_wait_seconds': 5,
                    'rtcm_timeout_seconds': 4}]),
            gate=C.gate(C.topic_has_data('/rtcm', c['t_rtcm']))))
    else:
        pre.append(launch.actions.LogInfo(msg='[gps] no NTRIP client started: GPS only, no corrections.'))

    return pre + C.chain('gps', steps, 1.0,
                         'ready. RTK state: ros2 topic echo /ublox_gps_node/navpvt --field flags '
                         '(67 = float, 131 = fixed; carrSoln is bits 6-7 of flags)')


def generate_launch_description():
    return launch.LaunchDescription(
        [launch.actions.DeclareLaunchArgument(k, default_value=v, description=d)
         for k, (v, d) in ARGS.items()]
        + C.dds_env()
        + [launch.actions.OpaqueFunction(function=_build)])
