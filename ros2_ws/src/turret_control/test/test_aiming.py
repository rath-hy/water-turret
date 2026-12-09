import math

import pytest

from turret_control.aiming import PID, AngleError, FireGate, angle_error, compute_command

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


ON = AngleError(yaw=0.0, pitch=0.0)
OFF = AngleError(yaw=math.radians(10), pitch=0.0)
FIRE_ARGS = dict(tolerance_rad=math.radians(2.0), hold_time=0.3, cooldown=2.0)


def test_fire_waits_for_hold_time():
    gate = FireGate()
    assert not gate.update(ON, 0.0, **FIRE_ARGS)
    assert not gate.update(ON, 0.2, **FIRE_ARGS)
    assert gate.update(ON, 0.3, **FIRE_ARGS)


def test_fire_needs_continuous_on_target():
    gate = FireGate()
    gate.update(ON, 0.0, **FIRE_ARGS)
    gate.update(OFF, 0.2, **FIRE_ARGS)       # swung off: timer restarts
    assert not gate.update(ON, 0.3, **FIRE_ARGS)
    assert gate.update(ON, 0.6, **FIRE_ARGS)


def test_fire_cooldown():
    gate = FireGate()
    gate.update(ON, 0.0, **FIRE_ARGS)
    assert gate.update(ON, 0.3, **FIRE_ARGS)
    assert not gate.update(ON, 1.0, **FIRE_ARGS)
    assert gate.update(ON, 2.4, **FIRE_ARGS)


def test_fire_reset_restarts_hold():
    gate = FireGate()
    gate.update(ON, 0.0, **FIRE_ARGS)
    gate.reset()
    assert not gate.update(ON, 0.3, **FIRE_ARGS)


# --- Projectile motion -------------------------------------------------------

from turret_control.aiming import GRAVITY, ballistic_error, launch_angle  # noqa: E402


def landing_height(distance, angle, speed):
    """Height of a drag-free shot when it has travelled `distance` horizontally."""
    t = distance / (speed * math.cos(angle))
    return speed * math.sin(angle) * t - GRAVITY * t * t / 2


def test_launch_angle_matches_textbook_range():
    # Level target: range R = v^2 sin(2e) / g  ->  e = asin(g R / v^2) / 2
    v, R = 6.0, 2.5
    assert launch_angle(R, 0.0, v) == pytest.approx(math.asin(GRAVITY * R / v ** 2) / 2)


@pytest.mark.parametrize('distance,height', [(1.0, 0.0), (2.0, 0.3), (3.0, -0.4), (1.5, 0.8)])
def test_launch_angle_lands_on_target(distance, height):
    v = 7.0
    e = launch_angle(distance, height, v)
    assert landing_height(distance, e, v) == pytest.approx(height, abs=1e-9)


def test_out_of_range_is_none():
    v = 4.0  # max level range v^2 / g = 1.63 m
    assert launch_angle(1.5, 0.0, v) is not None
    assert launch_angle(2.0, 0.0, v) is None
    assert launch_angle(0.0, 0.0, v) is None


def test_slower_water_needs_a_higher_angle():
    assert launch_angle(2.0, 0.0, 5.0) > launch_angle(2.0, 0.0, 8.0)


def test_lead_points_above_a_level_target():
    shot = ballistic_error(2.0, 0.0, 0.0, gun_elevation=0.0, speed=6.0)
    assert shot.lead > 0
    assert shot.error.pitch == pytest.approx(shot.launch_angle)  # gun is level: go up by all of it
    assert shot.error.yaw == pytest.approx(0.0)


def test_converged_aim_has_zero_error():
    # Gun already at the right angle: the target appears below the camera axis by
    # exactly the lead, and the pitch error is zero.
    v, D = 6.0, 2.0
    e = launch_angle(D, 0.0, v)
    # Target at (D, 0, 0) in the level frame, seen from a gun tilted up by e:
    x = D * math.cos(e)
    z = -D * math.sin(e)
    shot = ballistic_error(x, 0.0, z, gun_elevation=e, speed=v)
    assert shot.error.pitch == pytest.approx(0.0, abs=1e-9)
    assert shot.distance == pytest.approx(D)
    assert shot.height == pytest.approx(0.0, abs=1e-9)


def test_ballistic_out_of_range_is_none():
    assert ballistic_error(5.0, 0.0, 0.0, gun_elevation=0.0, speed=3.0) is None


def test_nozzle_offset_is_aimed_from_the_nozzle():
    # Nozzle 3 cm in front of and 3 cm above the camera. Gun at the angle that
    # lands water from the nozzle on a level target 2 m from the nozzle.
    v, D = 6.0, 2.0
    offset = (0.03, 0.0, 0.03)
    e = launch_angle(D, 0.0, v)
    # target in the gun frame, measured from the nozzle, then from the camera
    x = D * math.cos(e) + offset[0]
    z = -D * math.sin(e) + offset[2]
    shot = ballistic_error(x, 0.0, z, gun_elevation=e, speed=v, nozzle_offset=offset)
    assert shot.error.pitch == pytest.approx(0.0, abs=1e-9)
    # ignoring the offset, the target looks 3 cm higher from the camera than from the
    # nozzle, so the gun would tilt up even more and the water would land high
    assert ballistic_error(x, 0.0, z, gun_elevation=e, speed=v).error.pitch > 0


def test_sideways_nozzle_offset_shifts_yaw():
    # nozzle 5 cm left of the camera, target straight ahead of the camera
    shot = ballistic_error(2.0, 0.0, 0.0, 0.0, 6.0, nozzle_offset=(0.0, 0.05, 0.0))
    assert shot.error.yaw < 0  # target is to the right of the nozzle: turn right
