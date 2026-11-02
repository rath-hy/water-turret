"""Camera intrinsics file I/O. Pure Python, no ROS.

Written by turret_calibration's calibrate_camera, read by image_source_node.
(The RealSense publishes its own factory intrinsics; this is for webcams.)

    image_width: 640
    image_height: 480
    camera_matrix: [fx, 0, cx, 0, fy, cy, 0, 0, 1]
    distortion_coefficients: [k1, k2, p1, p2, k3]
"""

import math

import yaml


def save_intrinsics(path, width, height, K, D):
    data = {
        'image_width': int(width),
        'image_height': int(height),
        'camera_matrix': [float(v) for v in list(K.ravel())],
        'distortion_coefficients': [float(v) for v in list(D.ravel())],
    }
    with open(path, 'w') as f:
        yaml.safe_dump(data, f, default_flow_style=None)


def load_intrinsics(path):
    """Returns (width, height, K as a flat list of 9, D as a list)."""
    with open(path) as f:
        data = yaml.safe_load(f)
    return (data['image_width'], data['image_height'],
            list(data['camera_matrix']), list(data['distortion_coefficients']))


def guess_intrinsics(width, height, hfov_deg):
    """Ideal pinhole K (flat list) from the horizontal field of view.

    Good enough to get going with an uncalibrated webcam; calibrate for accuracy.
    """
    f = (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
    return [f, 0.0, width / 2.0, 0.0, f, height / 2.0, 0.0, 0.0, 1.0]
