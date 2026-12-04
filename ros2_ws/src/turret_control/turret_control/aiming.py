"""Aiming math for the control loop. Plain Python, no ROS.

The camera is fixed to the gun tip, so the target's position in the camera frame
is already the aiming error. Frame: x forward, y left, z up (meters).
"""

import math
from dataclasses import dataclass


@dataclass
class AngleError:
    yaw: float    # radians, + = target is to the left
    pitch: float  # radians, + = target is above


@dataclass
class Command:
    delta_elevation_deg: float  # + = gun up
    base_speed: float           # -1.0 (right) .. 1.0 (left), 0 = stop


STOP = Command(delta_elevation_deg=0.0, base_speed=0.0)


def angle_error(x: float, y: float, z: float) -> AngleError:
    """How far the gun must turn to point at a target at (x, y, z)."""
    yaw = math.atan2(y, x)
    pitch = math.atan2(z, math.hypot(x, y))
    return AngleError(yaw=yaw, pitch=pitch)


def compute_command(error: AngleError, elevation_gain: float, base_gain: float,
                    max_base_speed: float, tolerance_rad: float) -> Command:
    """Turn an angle error into a relative command.

    elevation_gain: fraction of the pitch error to correct per command (0..1).
        Below 1 so the gun doesn't overshoot while the servo is still moving.
    base_gain: base speed per radian of yaw error.
    tolerance_rad: errors smaller than this are treated as zero (on target).
    """
    pitch = 0.0 if abs(error.pitch) < tolerance_rad else error.pitch
    yaw = 0.0 if abs(error.yaw) < tolerance_rad else error.yaw

    delta_elevation_deg = elevation_gain * math.degrees(pitch)
    base_speed = max(-max_base_speed, min(max_base_speed, base_gain * yaw))
    return Command(delta_elevation_deg=delta_elevation_deg, base_speed=base_speed)
