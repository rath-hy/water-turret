"""Target position -> aim solution. Pure Python, no ROS.

This is the "kinematics" half of the planning node: it turns a target point in
turret_base into joint angles (azimuth, elevation) plus a launch speed, using
the ballistics solver for the vertical plane. Converting joint angles to servo
PWM is hardware-specific and lives in turret_hardware.actuators.
"""

from dataclasses import dataclass, field
import math
from typing import Optional

from turret_planning.ballistics import (
    GRAVITY, Shot, ShotLimits, TurretGeometry, azimuth_to, solve_shot)


@dataclass(frozen=True)
class PlannerConfig:
    geometry: TurretGeometry = field(default_factory=TurretGeometry)
    limits: ShotLimits = field(default_factory=ShotLimits)
    drag: float = 0.0
    gravity: float = GRAVITY
    speed_samples: int = 20
    # Empirical corrections, found by test-firing: added to the solution.
    azimuth_trim: float = 0.0    # rad
    elevation_trim: float = 0.0  # rad

    @classmethod
    def from_params(cls, p):
        """Build from a node's parameter snapshot (see turret_common.Params)."""
        return cls(
            geometry=TurretGeometry(p.pivot_height, p.nozzle_length),
            limits=ShotLimits(p.min_speed, p.max_speed,
                              math.radians(p.min_elevation_deg),
                              math.radians(p.max_elevation_deg),
                              p.allow_high_arc),
            drag=p.drag_coefficient,
            gravity=p.gravity,
            speed_samples=p.speed_samples,
            azimuth_trim=math.radians(p.azimuth_trim_deg),
            elevation_trim=math.radians(p.elevation_trim_deg),
        )


@dataclass(frozen=True)
class AimSolution:
    azimuth: float          # remaining base rotation, rad
    distance: float         # horizontal distance from the azimuth axis, m
    shot: Optional[Shot]    # None if the target can't be hit


def plan_aim(x: float, y: float, z: float, config: PlannerConfig) -> AimSolution:
    """Aim at a target at (x, y, z) in turret_base."""
    azimuth = azimuth_to(x, y) + config.azimuth_trim
    distance = math.hypot(x, y)
    shot = solve_shot(distance, z, config.geometry, config.limits,
                      config.drag, config.gravity, config.speed_samples)
    if shot is not None and config.elevation_trim:
        shot = Shot(shot.elevation + config.elevation_trim,
                    shot.launch_speed, shot.time_of_flight)
    return AimSolution(azimuth, distance, shot)
