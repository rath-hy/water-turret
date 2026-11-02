"""Projectile-motion aiming for the water stream. Pure Python, no ROS.

Everything happens in the vertical plane that contains the target:

    X = horizontal distance from the azimuth axis to the target  (m)
    Z = target height above the turret_base origin               (m)

The water leaves the nozzle tip, which sits `nozzle_length` from the elevation
pivot along the barrel; the pivot is `pivot_height` above turret_base. Because
the nozzle tip moves when the barrel tilts, the launch point depends on the
elevation angle we're solving for, so the solver handles that explicitly.

Physics (no drag), launch speed v at angle e from the nozzle tip (nx, nz):

    x(t) = nx + v cos(e) t
    z(t) = nz + v sin(e) t - g t^2 / 2

Eliminating t gives the trajectory height at horizontal distance dx = X - nx:

    z = nz + dx tan(e) - g dx^2 / (2 v^2 cos^2(e))

For a fixed launch point, setting z = Z and solving the quadratic in tan(e)
gives the two classic answers (low arc and high arc):

    tan(e) = (v^2 -+ sqrt(v^4 - g (g dx^2 + 2 dz v^2))) / (g dx)

An optional quadratic air-drag model (a = -k |v| v - g) is integrated
numerically; the drag-free solution seeds a secant search for the drag case.
"""

from dataclasses import dataclass
import math
from typing import Iterator, List, Optional, Tuple

GRAVITY = 9.81  # m/s^2


@dataclass(frozen=True)
class TurretGeometry:
    """Where the water comes out, relative to turret_base."""

    pivot_height: float = 0.0   # elevation pivot above the turret_base origin, m
    nozzle_length: float = 0.0  # pivot -> nozzle tip along the barrel, m

    def nozzle_position(self, elevation: float) -> Tuple[float, float]:
        """(horizontal, vertical) position of the nozzle tip for this elevation."""
        return (self.nozzle_length * math.cos(elevation),
                self.pivot_height + self.nozzle_length * math.sin(elevation))


@dataclass(frozen=True)
class ShotLimits:
    """What the hardware can physically do."""

    min_speed: float = 3.0        # slowest reliable stream, m/s
    max_speed: float = 6.0        # fastest stream (pump flat out), m/s
    min_elevation: float = math.radians(-20.0)
    max_elevation: float = math.radians(60.0)
    allow_high_arc: bool = False  # lobbed shots: slow and sensitive to error


@dataclass(frozen=True)
class Shot:
    """A ballistic solution."""

    elevation: float       # rad
    launch_speed: float    # m/s
    time_of_flight: float  # s


# ---------------------------------------------------------------------------
# Closed-form building blocks (fixed launch point, no drag)
# ---------------------------------------------------------------------------

def elevations_for_speed(dx: float, dz: float, speed: float,
                         g: float = GRAVITY) -> List[float]:
    """Launch angles that pass through (dx, dz) from the origin, no drag.

    Returns [low_arc, high_arc], or [] if `speed` can't reach the point.
    """
    if dx <= 1e-9 or speed <= 0.0:
        return []
    v2 = speed * speed
    disc = v2 * v2 - g * (g * dx * dx + 2.0 * dz * v2)
    if disc < 0.0:
        return []
    root = math.sqrt(disc)
    return [math.atan((v2 - root) / (g * dx)),
            math.atan((v2 + root) / (g * dx))]


def launch_speed_for(dx: float, dz: float, elevation: float,
                     g: float = GRAVITY) -> Optional[float]:
    """Inverse problem: speed needed at a given angle to pass through (dx, dz).

    Used by pump calibration: fire at a known angle, measure where the water
    lands, back out the launch speed. Returns None if no speed works (the point
    is above the line of the barrel).
    """
    c = math.cos(elevation)
    denom = 2.0 * c * c * (dx * math.tan(elevation) - dz)
    if dx <= 0.0 or denom <= 0.0:
        return None
    return math.sqrt(g * dx * dx / denom)


def minimum_speed(dx: float, dz: float, g: float = GRAVITY) -> float:
    """Smallest launch speed that can reach (dx, dz) at all, no drag."""
    return math.sqrt(g * (dz + math.hypot(dx, dz)))


# ---------------------------------------------------------------------------
# Trajectory integration (with optional drag)
# ---------------------------------------------------------------------------

def trajectory(speed: float, elevation: float,
               geometry: TurretGeometry = TurretGeometry(),
               drag: float = 0.0, g: float = GRAVITY, dt: float = 0.002,
               max_time: float = 5.0) -> Iterator[Tuple[float, float, float]]:
    """Yield (t, x, z) points along the stream, starting at the nozzle tip.

    `drag` is k in a = -k |v| v (units 1/m); 0 gives the ideal parabola.
    Semi-implicit Euler is plenty accurate at dt = 2 ms for ~1 s flights.
    """
    x, z = geometry.nozzle_position(elevation)
    vx = speed * math.cos(elevation)
    vz = speed * math.sin(elevation)
    t = 0.0
    yield t, x, z
    while t < max_time:
        s = math.hypot(vx, vz)
        vx += -drag * s * vx * dt
        vz += (-g - drag * s * vz) * dt
        x += vx * dt
        z += vz * dt
        t += dt
        yield t, x, z


def height_at_distance(speed: float, elevation: float, distance: float,
                       geometry: TurretGeometry = TurretGeometry(),
                       drag: float = 0.0, g: float = GRAVITY,
                       ) -> Optional[Tuple[float, float]]:
    """Stream height and time when it crosses horizontal `distance`.

    Returns None if the stream never gets that far (or starts beyond it).
    """
    prev = None
    for t, x, z in trajectory(speed, elevation, geometry, drag, g):
        if x >= distance:
            if prev is None:
                return None
            # Linear interpolation between the two samples around the crossing.
            pt, px, pz = prev
            f = (distance - px) / (x - px)
            return pz + f * (z - pz), pt + f * (t - pt)
        if prev is not None and x <= prev[1]:
            return None  # stopped moving forward
        prev = (t, x, z)
    return None


# ---------------------------------------------------------------------------
# Solver
# ---------------------------------------------------------------------------

def _solve_no_drag(X: float, Z: float, speed: float, geometry: TurretGeometry,
                   g: float, high_arc: bool) -> List[Tuple[float, float]]:
    """(elevation, time_of_flight) solutions at one speed, no drag.

    Always tries the low arc; also tries the high arc if `high_arc` is set.

    The launch point depends on the elevation, so iterate: guess a launch
    point, solve, move the launch point to the nozzle tip at that angle, repeat.
    It converges in a few steps because the nozzle is short compared to X.
    """
    solutions = []
    for branch in ((0, 1) if high_arc else (0,)):  # 0 = low arc, 1 = high arc
        nx, nz = 0.0, geometry.pivot_height
        elevation = None
        for _ in range(10):
            angles = elevations_for_speed(X - nx, Z - nz, speed, g)
            if not angles:
                elevation = None
                break
            new = angles[branch]
            converged = elevation is not None and abs(new - elevation) < 1e-6
            elevation = new
            nx, nz = geometry.nozzle_position(elevation)
            if converged:
                break
        if elevation is None or X - nx <= 0.0:
            continue
        tof = (X - nx) / (speed * math.cos(elevation))
        solutions.append((elevation, tof))
    return solutions


def _refine_with_drag(X: float, Z: float, speed: float, guess: float,
                      geometry: TurretGeometry, drag: float, g: float,
                      tol: float = 1e-3) -> Optional[Tuple[float, float]]:
    """Secant search on elevation so the drag trajectory passes through (X, Z)."""

    def error(e):
        hit = height_at_distance(speed, e, X, geometry, drag, g)
        return None if hit is None else (hit[0] - Z, hit[1])

    e0, e1 = guess, guess + math.radians(2.0)
    r0, r1 = error(e0), error(e1)
    for _ in range(30):
        if r0 is None or r1 is None:
            return None
        if abs(r1[0]) < tol:
            return e1, r1[1]
        slope = (r1[0] - r0[0]) / (e1 - e0)
        if abs(slope) < 1e-9:
            return None
        e0, r0 = e1, r1
        e1 = e1 - r1[0] / slope
        r1 = error(e1)
    return None


def solve_shot(X: float, Z: float,
               geometry: TurretGeometry = TurretGeometry(),
               limits: ShotLimits = ShotLimits(),
               drag: float = 0.0, g: float = GRAVITY,
               speed_samples: int = 20) -> Optional[Shot]:
    """Pick the best (elevation, speed) to hit a target at (X, Z).

    Tries speeds across [min_speed, max_speed]; keeps the solutions inside the
    elevation limits; returns the one with the shortest time of flight (fast,
    flat shots are the least sensitive to aim error, drag, and target motion).
    Returns None if nothing works.
    """
    if X <= 0.0:
        return None
    if speed_samples <= 1 or limits.max_speed <= limits.min_speed:
        speeds = [limits.max_speed]
    else:
        step = (limits.max_speed - limits.min_speed) / (speed_samples - 1)
        speeds = [limits.min_speed + i * step for i in range(speed_samples)]

    best = None
    for speed in speeds:
        candidates = _solve_no_drag(X, Z, speed, geometry, g, limits.allow_high_arc)
        if drag > 0.0:
            refined = [_refine_with_drag(X, Z, speed, e, geometry, drag, g)
                       for e, _ in candidates]
            candidates = [c for c in refined if c is not None]
        for elevation, tof in candidates:
            if not (limits.min_elevation <= elevation <= limits.max_elevation):
                continue
            if best is None or tof < best.time_of_flight:
                best = Shot(elevation, speed, tof)
    return best


def azimuth_to(x: float, y: float) -> float:
    """Base rotation that points the turret at (x, y) in turret_base, rad."""
    return math.atan2(y, x)
