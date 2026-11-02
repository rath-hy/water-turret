"""Camera geometry: pixels -> 3D points -> turret frame. Pure numpy, no ROS.

Frames:
  * optical frame (OpenCV/RealSense convention): x right, y down, z forward
  * camera body frame (REP-103): x forward, y left, z up, same origin
  * turret_base: where the planner wants targets

The camera is bolted to the rotating base, so the camera -> turret_base
transform is a constant, measured once (turret_calibration calibrate_extrinsic)
and passed in as parameters: camera_xyz (m) and camera_rpy_deg.
"""

import math
from typing import Sequence, Tuple

import numpy as np

# Rotation taking a vector from the optical frame into the body frame:
# body x = optical z, body y = -optical x, body z = -optical y.
OPTICAL_TO_BODY = np.array([[0.0, 0.0, 1.0],
                            [-1.0, 0.0, 0.0],
                            [0.0, -1.0, 0.0]])


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Fixed-axis roll (x), then pitch (y), then yaw (z): R = Rz @ Ry @ Rx."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def matrix_to_rpy(R: np.ndarray) -> Tuple[float, float, float]:
    """Inverse of rpy_to_matrix (pitch kept in [-90°, 90°])."""
    pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    roll = math.atan2(R[2, 1], R[2, 2])
    yaw = math.atan2(R[1, 0], R[0, 0])
    return roll, pitch, yaw


def matrix_to_quaternion(R: np.ndarray) -> Tuple[float, float, float, float]:
    """Rotation matrix -> (x, y, z, w), for TF messages."""
    trace = R[0, 0] + R[1, 1] + R[2, 2]
    if trace > 0.0:
        s = 2.0 * math.sqrt(trace + 1.0)
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s,
                (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    i = int(np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2.0 * math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k])
    q = [0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    w = (R[k, j] - R[j, k]) / s
    return q[0], q[1], q[2], w


class CameraMount:
    """Pose of the camera body frame in turret_base.

        p_turret = R_mount @ (OPTICAL_TO_BODY @ p_optical) + t_mount
    """

    def __init__(self, xyz: Sequence[float] = (0.0, 0.0, 0.0),
                 rpy: Sequence[float] = (0.0, 0.0, 0.0)):
        self.translation = np.asarray(xyz, dtype=float)
        self.rotation = rpy_to_matrix(*rpy)

    def optical_to_turret(self, point) -> np.ndarray:
        return self.rotation @ (OPTICAL_TO_BODY @ np.asarray(point, dtype=float)) \
            + self.translation


def deproject(u: float, v: float, depth: float, K: np.ndarray) -> np.ndarray:
    """Pixel + depth (along the optical axis) -> 3D point in the optical frame."""
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    return np.array([(u - cx) / fx * depth, (v - cy) / fy * depth, depth])
