"""The real turret: camera -> perception -> planning -> patrol -> Arduino.

    ros2 launch turret_bringup robot.launch.py                 # RealSense, disarmed
    ros2 launch turret_bringup robot.launch.py armed:=true     # actually fire
    ros2 launch turret_bringup robot.launch.py camera:=webcam webcam_source:=0
    ros2 launch turret_bringup robot.launch.py dry_run:=true   # no Arduino, just log

camera:=realsense needs the realsense2_camera package (ros-humble-realsense2-camera).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from turret_common import frames
from turret_bringup import config as config_io
from turret_bringup.description import urdf_from_config


def camera_actions(camera, webcam_source):
    if camera == 'realsense':
        rs_launch = os.path.join(get_package_share_directory('realsense2_camera'),
                                 'launch', 'rs_launch.py')
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rs_launch),
            launch_arguments={'align_depth.enable': 'true',
                              'pointcloud.enable': 'false'}.items())]
    if camera == 'webcam':
        return [Node(package='turret_perception', executable='image_source_node',
                     name='image_source', parameters=[{'source': webcam_source}])]
    if camera == 'none':
        return []
    raise RuntimeError(f"camera must be realsense, webcam, or none (got '{camera}')")


def launch_setup(context):
    share = get_package_share_directory('turret_bringup')
    armed = LaunchConfiguration('armed').perform(context).lower() == 'true'
    overrides = {'patrol': {'armed': armed}}
    port = LaunchConfiguration('port').perform(context)
    if LaunchConfiguration('dry_run').perform(context).lower() == 'true':
        overrides['hardware'] = {'port': ''}
    elif port != 'from_config':
        overrides['hardware'] = {'port': port}
    config = config_io.with_overrides(LaunchConfiguration('config').perform(context), overrides)

    actions = camera_actions(LaunchConfiguration('camera').perform(context),
                             LaunchConfiguration('webcam_source').perform(context))
    actions += [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf_from_config(config)}]),
        # So the same RViz config (fixed frame "world") works on the real robot.
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', frames.WORLD, '--child-frame-id', frames.BASE_LINK]),
        Node(package='turret_perception', executable='perception_node', name='perception',
             parameters=[config], output='screen'),
        Node(package='turret_planning', executable='planning_node', name='planning',
             parameters=[config], output='screen'),
        Node(package='turret_patrol', executable='patrol_node', name='patrol',
             parameters=[config], output='screen'),
        Node(package='turret_hardware', executable='hardware_node', name='hardware',
             parameters=[config], output='screen'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(share, 'rviz', 'turret.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]
    return actions


def generate_launch_description():
    share = get_package_share_directory('turret_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=os.path.join(share, 'config', 'turret.yaml')),
        DeclareLaunchArgument('camera', default_value='realsense',
                              description='realsense | webcam | none'),
        DeclareLaunchArgument('webcam_source', default_value='0'),
        DeclareLaunchArgument('port', default_value='from_config',
                              description='serial port, e.g. /dev/ttyACM0'),
        DeclareLaunchArgument('dry_run', default_value='false',
                              description='true = no Arduino, only log commands'),
        DeclareLaunchArgument('armed', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])
