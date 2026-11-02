import math
from types import SimpleNamespace

import pytest

from turret_planning.ballistics import ShotLimits, TurretGeometry
from turret_planning.planner import PlannerConfig, plan_aim

CONFIG = PlannerConfig(geometry=TurretGeometry(0.1, 0.08),
                       limits=ShotLimits(3.0, 6.0, math.radians(-20), math.radians(60)))


def test_target_straight_ahead():
    aim = plan_aim(2.0, 0.0, 0.0, CONFIG)
    assert aim.azimuth == pytest.approx(0.0)
    assert aim.distance == pytest.approx(2.0)
    assert aim.shot is not None


def test_target_to_the_left_and_behind():
    aim = plan_aim(-1.0, 1.0, 0.0, CONFIG)
    assert aim.azimuth == pytest.approx(3 * math.pi / 4)
    assert aim.distance == pytest.approx(math.sqrt(2))


def test_unreachable_still_reports_azimuth():
    aim = plan_aim(0.0, 30.0, 0.0, CONFIG)
    assert aim.shot is None
    assert aim.azimuth == pytest.approx(math.pi / 2)


def test_trims_are_applied():
    trimmed = PlannerConfig(geometry=CONFIG.geometry, limits=CONFIG.limits,
                            azimuth_trim=0.1, elevation_trim=0.05)
    base, aim = plan_aim(2.0, 0.0, 0.0, CONFIG), plan_aim(2.0, 0.0, 0.0, trimmed)
    assert aim.azimuth == pytest.approx(base.azimuth + 0.1)
    assert aim.shot.elevation == pytest.approx(base.shot.elevation + 0.05)


def test_from_params_converts_degrees():
    p = SimpleNamespace(gravity=9.81, pivot_height=0.1, nozzle_length=0.08,
                        drag_coefficient=0.0, min_speed=3.0, max_speed=6.0,
                        min_elevation_deg=-20.0, max_elevation_deg=60.0,
                        allow_high_arc=False, speed_samples=20,
                        azimuth_trim_deg=0.0, elevation_trim_deg=90.0)
    cfg = PlannerConfig.from_params(p)
    assert cfg.limits.max_elevation == pytest.approx(math.radians(60))
    assert cfg.elevation_trim == pytest.approx(math.pi / 2)
