import math

import pytest

from turret_planning.ballistics import ShotLimits, solve_shot
from turret_sim.world import SimConfig, SimWorld


def world(targets, **kw):
    return SimWorld(SimConfig(noise_std=0.0, respawn_on_hit=False, **kw), targets, seed=1)


def test_base_turns_and_wraps():
    w = world([])
    w.step(1.0, 0.5, 0.0)
    assert w.yaw == pytest.approx(1.5)
    w.step(1.0, 1.0, 0.0)
    assert w.yaw == pytest.approx(4.5 - 2 * math.pi)


def test_elevation_slew_limited():
    w = world([])
    w.step(0.1, 0.0, 1.0)
    assert w.elevation == pytest.approx(0.4)


def test_targets_rotate_into_view():
    w = world([(0.0, 2.0, 0.0)])          # 90° to the left
    assert w.visible_targets() == []
    w.yaw = math.pi / 2
    (i, (x, y, z)), = w.visible_targets()
    assert (x, y, z) == pytest.approx((2.0, 0.0, 0.0))


def test_planned_shot_hits():
    target = (2.0, 0.0, 0.1)
    w = world([target])
    shot = solve_shot(2.0, 0.1, w.config.geometry, ShotLimits())
    w.elevation = shot.elevation
    result = w.fire(shot.launch_speed)
    assert result.hit_index == 0
    assert result.miss_distance < 0.02
    assert w.hits == [1]


def test_speed_error_causes_miss():
    w = world([(3.0, 0.0, 0.0)], speed_error=0.2)
    shot = solve_shot(3.0, 0.0, w.config.geometry, ShotLimits())
    w.elevation = shot.elevation
    assert w.fire(shot.launch_speed).hit_index is None
