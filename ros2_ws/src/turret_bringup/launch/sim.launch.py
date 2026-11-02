"""Full pipeline against the simulator: no camera, no Arduino.

    ros2 launch turret_bringup sim.launch.py              # with RViz
    ros2 launch turret_bringup sim.launch.py rviz:=false  # headless

sim (fake camera + turret) -> planning -> patrol -> sim
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from turret_bringup import config as config_io
from turret_bringup.description import urdf_from_config


def launch_setup(context):
    share = get_package_share_directory('turret_bringup')
    armed = LaunchConfiguration('armed').perform(context).lower() == 'true'
    config = config_io.with_overrides(LaunchConfiguration('config').perform(context),
                                      {'patrol': {'armed': armed}})
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf_from_config(config)}]),
        Node(package='turret_sim', executable='sim_node', name='sim',
             parameters=[config], output='screen'),
        Node(package='turret_planning', executable='planning_node', name='planning',
             parameters=[config], output='screen'),
        Node(package='turret_patrol', executable='patrol_node', name='patrol',
             parameters=[config], output='screen'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(share, 'rviz', 'turret.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    share = get_package_share_directory('turret_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=os.path.join(share, 'config', 'turret.yaml')),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('armed', default_value='true',
                              description='the sim fires simulated water, so arm by default'),
        OpaqueFunction(function=launch_setup),
    ])
