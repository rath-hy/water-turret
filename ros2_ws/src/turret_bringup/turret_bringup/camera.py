"""Launch actions that start a camera, shared by robot.launch.py and camera_test.launch.py."""

import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


# 640x480 at 15 fps is plenty for ArUco and is ~4x less USB traffic than the
# RealSense defaults (1280x720 color + 848x480 depth at 30 fps), which dropped
# frames and disconnected on the Pi 5. Format: 'width,height,fps'.
DEFAULT_COLOR_PROFILE = '640,480,15'
DEFAULT_DEPTH_PROFILE = '640,480,15'


def camera_actions(camera, webcam_source='0', color_profile=DEFAULT_COLOR_PROFILE,
                   depth_profile=DEFAULT_DEPTH_PROFILE):
    """camera: 'realsense' | 'webcam' | 'none'. All publish the RealSense topic names."""
    if camera == 'realsense':
        rs_launch = os.path.join(get_package_share_directory('realsense2_camera'),
                                 'launch', 'rs_launch.py')
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rs_launch),
            launch_arguments={'align_depth.enable': 'true',
                              'pointcloud.enable': 'false',
                              'rgb_camera.color_profile': color_profile,
                              'depth_module.depth_profile': depth_profile,
                              'enable_gyro': 'false', 'enable_accel': 'false',
                              'enable_infra1': 'false', 'enable_infra2': 'false'}.items())]
    if camera == 'webcam':
        return [Node(package='turret_perception', executable='image_source_node',
                     name='image_source', parameters=[{'source': webcam_source}])]
    if camera == 'none':
        return []
    raise RuntimeError(f"camera must be realsense, webcam, or none (got '{camera}')")
