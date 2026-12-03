"""Camera-only test: RealSense -> perception -> browser view. No Arduino, no turret.

    ros2 launch turret_bringup camera_test.launch.py
    ros2 launch turret_bringup camera_test.launch.py mode:=color     # HSV blob instead of ArUco
    ros2 launch turret_bringup camera_test.launch.py camera:=webcam  # laptop webcam
    ros2 launch turret_bringup camera_test.launch.py color_profile:=1280,720,30  # sharper
    ros2 launch turret_bringup camera_test.launch.py dictionary:=DICT_6X6_250 marker_size:=0.04

Then open http://<pi-hostname>.local:8080 in a browser on the same Wi-Fi.

The camera extrinsic is forced to zero here, so the reported position is
measured from the camera itself: x = straight out of the lens, y = left,
z = up. That's what you compare against a tape measure.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from turret_bringup import config as config_io
from turret_bringup.camera import DEFAULT_COLOR_PROFILE, DEFAULT_DEPTH_PROFILE, camera_actions


def launch_setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    perception = {'camera_xyz': [0.0, 0.0, 0.0], 'camera_rpy_deg': [0.0, 0.0, 0.0],
                  'mode': arg('mode')}
    marker_size = arg('marker_size')
    if marker_size:
        perception['marker_size'] = float(marker_size)
    if arg('dictionary'):
        perception['aruco_dictionary'] = arg('dictionary')
    if arg('target_id'):
        perception['target_id'] = int(arg('target_id'))
    config = config_io.with_overrides(arg('config'), {'perception': perception})
    return camera_actions(arg('camera'), arg('webcam_source'),
                          arg('color_profile'), arg('depth_profile')) + [
        Node(package='turret_perception', executable='perception_node', name='perception',
             parameters=[config], output='screen'),
        Node(package='turret_perception', executable='web_view_node', name='web_view',
             output='screen'),
    ]


def generate_launch_description():
    share = get_package_share_directory('turret_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=os.path.join(share, 'config', 'turret.yaml')),
        DeclareLaunchArgument('camera', default_value='realsense',
                              description='realsense | webcam'),
        DeclareLaunchArgument('webcam_source', default_value='0'),
        DeclareLaunchArgument('color_profile', default_value=DEFAULT_COLOR_PROFILE,
                              description="RealSense color 'width,height,fps'"),
        DeclareLaunchArgument('depth_profile', default_value=DEFAULT_DEPTH_PROFILE,
                              description="RealSense depth 'width,height,fps'"),
        DeclareLaunchArgument('mode', default_value='aruco', description='aruco | color'),
        DeclareLaunchArgument('marker_size', default_value='',
                              description='black square edge in meters, e.g. 0.05 '
                                          '(default: the value in turret.yaml)'),
        DeclareLaunchArgument('dictionary', default_value='',
                              description='ArUco dictionary, e.g. DICT_4X4_50, DICT_5X5_100, '
                                          'DICT_6X6_250 (default: the value in turret.yaml)'),
        DeclareLaunchArgument('target_id', default_value='',
                              description='only track this tag id; -1 = any '
                                          '(default: the value in turret.yaml)'),
        OpaqueFunction(function=launch_setup),
    ])
