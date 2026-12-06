"""Launch actions that start the RealSense camera."""

import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


# 640x480 at 15 fps is plenty for ArUco and is ~4x less USB traffic than the
# RealSense defaults (1280x720 color + 848x480 depth at 30 fps), which dropped
# frames and disconnected on the Pi 5. Format: 'width,height,fps'.
DEFAULT_COLOR_PROFILE = '640,480,15'
DEFAULT_DEPTH_PROFILE = '640,480,15'


def camera_actions(color_profile=DEFAULT_COLOR_PROFILE, depth_profile=DEFAULT_DEPTH_PROFILE):
    """Start the RealSense driver with color + depth aligned to color."""
    rs_launch = os.path.join(get_package_share_directory('realsense2_camera'),
                             'launch', 'rs_launch.py')
    include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(rs_launch),
        launch_arguments={'align_depth.enable': 'true',
                          'pointcloud.enable': 'false',
                          'rgb_camera.color_profile': color_profile,
                          'depth_module.depth_profile': depth_profile,
                          'enable_gyro': 'false', 'enable_accel': 'false',
                          'enable_infra1': 'false', 'enable_infra2': 'false',
                          # Short fixed exposure: less motion blur when the turret moves.
                          'rgb_camera.enable_auto_exposure': 'false',
                          'rgb_camera.exposure': '100',   # 0.1 ms units; try 50-150
                          'rgb_camera.gain': '128'}.items())
    # forwarding=False: don't pass our own launch args (mode, marker_size, ...) to the
    # RealSense launch file, which warns about every name it doesn't know.
    return [GroupAction([include], forwarding=False)]
