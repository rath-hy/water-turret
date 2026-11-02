"""Simulated turret + targets. Pure Python, no ROS.

Replaces the camera, perception, and hardware so the planning and patrol
nodes can be exercised end to end before the turret exists:

  * the base turns at base_speed * base_max_rate (like the continuous servo)
  * the elevation joint slews toward its command at a limited rate
  * targets sit at fixed world positions; the "camera" (on the rotating base)
    sees those inside its field of view, with a little noise
  * firing traces the water stream with the same ballistics model the planner
    uses (optionally with a launch-speed error) and checks for a hit
"""

from dataclasses import dataclass
import math
import random
from typing import List, Optional, Tuple

from turret_planning.ballistics import GRAVITY, TurretGeometry, trajectory

Vec3 = Tuple[float, float, float]


@dataclass
class SimConfig:
    geometry: TurretGeometry = TurretGeometry(0.10, 0.08)
    gravity: float = GRAVITY
    drag: float = 0.0
    base_max_rate: float = 3.0          # rad/s at base_speed = 1
    elevation_slew_rate: float = 4.0    # rad/s
    hfov: float = math.radians(69.0)    # RealSense D435 color
    vfov: float = math.radians(42.0)
    max_range: float = 6.0              # m
    noise_std: float = 0.01             # m, per axis
    target_radius: float = 0.10         # m
    speed_error: float = 0.0            # fraction; models pump calibration error
    respawn_on_hit: bool = True
    spawn_min_range: float = 1.0
    spawn_max_range: float = 4.0


@dataclass
class ShotResult:
    points: List[Vec3]          # stream, world frame
    hit_index: Optional[int]    # which target was hit, if any
    miss_distance: float        # closest approach to the nearest target, m


class SimWorld:

    def __init__(self, config: SimConfig, targets: List[Vec3], seed: Optional[int] = None):
        self.config = config
        self.targets = list(targets)
        self.hits = [0] * len(self.targets)
        self.yaw = 0.0          # azimuth joint, rad
        self.elevation = 0.0    # elevation joint, rad
        self.rng = random.Random(seed)

    # -- motion ---------------------------------------------------------------

    def step(self, dt: float, base_speed: float, elevation_command: float):
        cfg = self.config
        speed = max(-1.0, min(1.0, base_speed))
        self.yaw = _wrap(self.yaw + speed * cfg.base_max_rate * dt)
        max_step = cfg.elevation_slew_rate * dt
        self.elevation += max(-max_step, min(max_step, elevation_command - self.elevation))

    # -- sensing --------------------------------------------------------------

    def to_turret(self, p: Vec3) -> Vec3:
        """World point -> turret_base (rotate by -yaw about z)."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return (c * p[0] + s * p[1], -s * p[0] + c * p[1], p[2])

    def visible_targets(self, noisy: bool = True) -> List[Tuple[int, Vec3]]:
        """(index, turret-frame position) of targets inside the camera's view."""
        cfg = self.config
        seen = []
        for i, target in enumerate(self.targets):
            x, y, z = self.to_turret(target)
            dist = math.hypot(x, y)
            if x <= 0.0 or dist > cfg.max_range:
                continue
            if abs(math.atan2(y, x)) > cfg.hfov / 2 or abs(math.atan2(z, dist)) > cfg.vfov / 2:
                continue
            if noisy and cfg.noise_std > 0.0:
                x, y, z = (v + self.rng.gauss(0.0, cfg.noise_std) for v in (x, y, z))
            seen.append((i, (x, y, z)))
        return seen

    def nearest_visible(self, noisy: bool = True) -> Optional[Tuple[int, Vec3]]:
        seen = self.visible_targets(noisy)
        return min(seen, key=lambda s: math.hypot(s[1][0], s[1][1])) if seen else None

    # -- firing ---------------------------------------------------------------

    def fire(self, launch_speed: float) -> ShotResult:
        cfg = self.config
        speed = launch_speed * (1.0 + cfg.speed_error)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        points = []
        for _t, horizontal, z in trajectory(speed, self.elevation, cfg.geometry,
                                            cfg.drag, cfg.gravity, dt=0.005, max_time=3.0):
            points.append((c * horizontal, s * horizontal, z))
            if z < -1.0:
                break

        best_i, best_d = None, math.inf
        for i, target in enumerate(self.targets):
            d = min(math.dist(p, target) for p in points)
            if d < best_d:
                best_i, best_d = i, d
        hit = best_i if best_d <= cfg.target_radius else None
        if hit is not None:
            self.hits[hit] += 1
            if cfg.respawn_on_hit:
                self.targets[hit] = self.random_target()
        return ShotResult(points, hit, best_d)

    def random_target(self) -> Vec3:
        cfg = self.config
        r = self.rng.uniform(cfg.spawn_min_range, cfg.spawn_max_range)
        a = self.rng.uniform(-math.pi, math.pi)
        return (r * math.cos(a), r * math.sin(a), self.rng.uniform(-0.1, 0.4))


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))
