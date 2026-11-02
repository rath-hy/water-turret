import math

import pytest

from turret_planning.ballistics import (
    GRAVITY, ShotLimits, TurretGeometry, azimuth_to, elevations_for_speed,
    height_at_distance, launch_speed_for, minimum_speed, solve_shot)

GEOM = TurretGeometry(pivot_height=0.15, nozzle_length=0.10)
WIDE = ShotLimits(min_speed=2.0, max_speed=8.0,
                  min_elevation=math.radians(-45), max_elevation=math.radians(85))


def test_max_range_is_at_45_degrees():
    v = 5.0
    angles = elevations_for_speed(v * v / GRAVITY, 0.0, v)
    assert angles == pytest.approx([math.pi / 4, math.pi / 4], abs=1e-6)


def test_out_of_reach_returns_nothing():
    assert elevations_for_speed(100.0, 0.0, 5.0) == []
    assert elevations_for_speed(0.0, 1.0, 5.0) == []


def test_minimum_speed_is_the_reachability_boundary():
    dx, dz = 3.0, 0.5
    v = minimum_speed(dx, dz)
    assert elevations_for_speed(dx, dz, v * 1.001)
    assert not elevations_for_speed(dx, dz, v * 0.999)


def test_launch_speed_for_inverts_elevations_for_speed():
    dx, dz, v = 2.5, -0.3, 6.0
    for e in elevations_for_speed(dx, dz, v):
        assert launch_speed_for(dx, dz, e) == pytest.approx(v, rel=1e-9)


@pytest.mark.parametrize('X,Z', [(1.0, 0.0), (2.0, -0.2), (3.0, 0.5), (0.5, 0.3), (4.0, -0.5)])
def test_solution_hits_target_without_drag(X, Z):
    shot = solve_shot(X, Z, GEOM, WIDE)
    assert shot is not None
    z, t = height_at_distance(shot.launch_speed, shot.elevation, X, GEOM)
    assert z == pytest.approx(Z, abs=0.01)  # within 1 cm
    assert t == pytest.approx(shot.time_of_flight, abs=0.01)


@pytest.mark.parametrize('X,Z', [(1.5, 0.0), (3.0, 0.3)])
def test_solution_hits_target_with_drag(X, Z):
    drag = 0.05
    shot = solve_shot(X, Z, GEOM, WIDE, drag=drag)
    assert shot is not None
    z, _ = height_at_distance(shot.launch_speed, shot.elevation, X, GEOM, drag)
    assert z == pytest.approx(Z, abs=0.01)
    # Drag makes the stream fall short, so it needs a higher angle than no drag.
    ideal = solve_shot(X, Z, GEOM, WIDE)
    assert shot.elevation > ideal.elevation


def test_prefers_fastest_flattest_shot():
    shot = solve_shot(2.0, 0.0, GEOM, WIDE)
    assert shot.launch_speed == pytest.approx(WIDE.max_speed)
    assert shot.elevation < math.radians(45)


def test_respects_elevation_limits():
    limits = ShotLimits(min_speed=2.0, max_speed=8.0,
                        min_elevation=math.radians(10), max_elevation=math.radians(60))
    # A close, low target wants a flat/negative angle at full speed, so the
    # solver has to slow the stream down to stay above 10 degrees.
    shot = solve_shot(1.0, 0.0, GEOM, limits)
    assert shot is not None
    assert limits.min_elevation <= shot.elevation <= limits.max_elevation
    assert shot.launch_speed < limits.max_speed


def test_unreachable_target_returns_none():
    assert solve_shot(50.0, 0.0, GEOM, WIDE) is None
    assert solve_shot(-1.0, 0.0, GEOM, WIDE) is None


def test_high_arc_only_when_allowed():
    # Target too high for any low arc within limits, only a lob works.
    limits = ShotLimits(min_speed=5.0, max_speed=5.0,
                        min_elevation=math.radians(50), max_elevation=math.radians(85))
    assert solve_shot(1.5, 0.0, GEOM, limits) is None
    lob = ShotLimits(min_speed=5.0, max_speed=5.0, min_elevation=math.radians(50),
                     max_elevation=math.radians(85), allow_high_arc=True)
    shot = solve_shot(1.5, 0.0, GEOM, lob)
    assert shot is not None and shot.elevation > math.radians(50)


def test_azimuth():
    assert azimuth_to(1.0, 0.0) == 0.0
    assert azimuth_to(0.0, 1.0) == pytest.approx(math.pi / 2)  # target on the left
    assert azimuth_to(1.0, -1.0) == pytest.approx(-math.pi / 4)
