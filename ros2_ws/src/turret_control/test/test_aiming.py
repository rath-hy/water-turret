import math

import pytest

from turret_control.aiming import AngleError, angle_error, compute_command

GAINS = dict(elevation_gain=0.3, base_gain=1.0, max_base_speed=0.5,
             tolerance_rad=math.radians(1.0))


def test_straight_ahead_is_zero_error():
    e = angle_error(2.0, 0.0, 0.0)
    assert e.yaw == pytest.approx(0.0)
    assert e.pitch == pytest.approx(0.0)


def test_left_and_up_are_positive():
    e = angle_error(1.0, 1.0, 0.0)
    assert e.yaw == pytest.approx(math.radians(45))
    e = angle_error(1.0, 0.0, 1.0)
    assert e.pitch == pytest.approx(math.radians(45))


def test_right_and_down_are_negative():
    e = angle_error(1.0, -0.5, -0.5)
    assert e.yaw < 0
    assert e.pitch < 0


def test_command_corrects_a_fraction_of_pitch():
    c = compute_command(AngleError(yaw=0.0, pitch=math.radians(10)), **GAINS)
    assert c.delta_elevation_deg == pytest.approx(3.0)  # 0.3 * 10 deg
    assert c.base_speed == 0.0


def test_base_speed_is_clamped():
    c = compute_command(AngleError(yaw=math.radians(90), pitch=0.0), **GAINS)
    assert c.base_speed == pytest.approx(0.5)
    c = compute_command(AngleError(yaw=-math.radians(90), pitch=0.0), **GAINS)
    assert c.base_speed == pytest.approx(-0.5)


def test_small_errors_count_as_on_target():
    c = compute_command(AngleError(yaw=math.radians(0.5), pitch=math.radians(-0.5)), **GAINS)
    assert c.delta_elevation_deg == 0.0
    assert c.base_speed == 0.0
