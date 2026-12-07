import math

import pytest

from turret_control.aiming import PID, AngleError, angle_error, compute_command

TOLERANCE = math.radians(1.0)
DT = 1 / 15


def command(yaw, pitch):
    """One command from fresh P-only controllers (elevation kp 0.3, base kp 1.0)."""
    return compute_command(AngleError(yaw=yaw, pitch=pitch), PID(kp=0.3),
                           PID(kp=1.0, output_limit=0.5), DT, TOLERANCE)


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
    c = command(0.0, math.radians(10))
    assert c.delta_elevation_deg == pytest.approx(3.0)  # 0.3 * 10 deg
    assert c.base_speed == 0.0


def test_base_speed_is_clamped():
    c = command(math.radians(90), 0.0)
    assert c.base_speed == pytest.approx(0.5)
    c = command(-math.radians(90), 0.0)
    assert c.base_speed == pytest.approx(-0.5)


def test_small_errors_count_as_on_target():
    c = command(math.radians(0.5), math.radians(-0.5))
    assert c.delta_elevation_deg == 0.0
    assert c.base_speed == 0.0


def test_pid_proportional_only():
    assert PID(kp=2.0).update(0.1, DT) == pytest.approx(0.2)


def test_pid_derivative_brakes_when_error_shrinks():
    pid = PID(kp=0.0, kd=1.0, d_smoothing=0.0)
    pid.update(1.0, DT)
    assert pid.update(0.5, DT) < 0  # error falling -> negative push


def test_pid_integral_accumulates_and_resets():
    pid = PID(kp=0.0, ki=1.0)
    pid.update(1.0, 0.5)
    assert pid.update(1.0, 0.5) == pytest.approx(1.0)
    pid.reset()
    assert pid.update(0.0, 0.5) == pytest.approx(0.0)


def test_pid_anti_windup_while_saturated():
    pid = PID(kp=0.0, ki=1.0, output_limit=0.5)
    for _ in range(100):
        assert pid.update(1.0, 0.1) <= 0.5
    assert pid.integral < 1.0  # didn't wind up to 10
