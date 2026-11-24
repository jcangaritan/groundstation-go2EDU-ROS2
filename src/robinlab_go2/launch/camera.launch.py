"""camera.launch.py - RealSense D435i, COLOUR ONLY (no depth, no infrared, no IMU, no point cloud).

    ros2 launch robinlab_go2 camera.launch.py
    ros2 launch robinlab_go2 camera.launch.py color_profile:=424x240x15

Publishes /camera/camera/color/image_raw (+ camera_info, metadata). Depth is off because the depth
pipeline costs USB bandwidth and CPU and nothing here uses it.
No dependency on the other launch files: it can start at any time.
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import _chain as C  # noqa: E402

ARGS = {
    'color_profile': ('640x480x15', 'WIDTHxHEIGHTxFPS'),
    'image_topic': ('/camera/camera/color/image_raw', 'topic that proves the camera works'),
    't_camera': ('40', 'max seconds waiting for the first image'),
}


def _build(context):
    c = {k: LaunchConfiguration(k).perform(context) for k in ARGS}
    rs = ['ros2', 'launch', 'realsense2_camera', 'rs_launch.py',
          f'rgb_camera.color_profile:={c["color_profile"]}',
          'enable_color:=true',
          'enable_depth:=false', 'enable_infra1:=false', 'enable_infra2:=false',
          'enable_gyro:=false', 'enable_accel:=false',
          'pointcloud.enable:=false', 'align_depth.enable:=false']
    steps = [dict(name='RealSense colour',
                  main=ExecuteProcess(cmd=rs, name='realsense', output='screen', emulate_tty=True,
                                      sigterm_timeout='10'),
                  gate=C.gate(C.topic_has_data(c['image_topic'], c['t_camera'])))]
    return C.chain('camera', steps, 0.1, f'ready: {c["image_topic"]} is publishing.')


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in ARGS.items()]
        + C.dds_env() + [OpaqueFunction(function=_build)])
