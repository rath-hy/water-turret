import math

import pytest

from turret_hardware.actuators import ContinuousServo, PositionServo, PumpCurve
from turret_hardware.protocol import Command, decode


def test_position_servo_endpoints_and_center():
    servo = PositionServo(min_us=500, max_us=2500, zero_deg=90.0)
    assert servo.angle_to_us(0.0) == 1500
    assert servo.angle_to_us(math.radians(90)) == 2500
    assert servo.angle_to_us(math.radians(-90)) == 500


def test_position_servo_direction_and_limits():
    servo = PositionServo(zero_deg=90.0, direction=-1, limit_min_deg=30.0, limit_max_deg=150.0)
    assert servo.angle_to_us(math.radians(10)) < 1500    # reversed
    assert servo.angle_to_us(math.radians(-89)) == servo.angle_to_us(math.radians(-60))  # clamped


def test_continuous_servo_stop_deadband_and_saturation():
    base = ContinuousServo(stop_us=1500, span_us=500, deadband_us=30)
    assert base.speed_to_us(0.0) == 1500
    assert base.speed_to_us(0.01) > 1530 - 1     # jumps past the deadband
    assert base.speed_to_us(1.0) == 2000
    assert base.speed_to_us(-5.0) == 1000        # clamped to -1
    assert ContinuousServo(direction=-1).speed_to_us(1.0) == 1000


def test_pump_curve_interpolates_and_clamps():
    pump = PumpCurve(speeds=(3.0, 5.0, 6.0), duties=(100, 200, 255))
    assert pump.speed_to_duty(0.0) == 0
    assert pump.speed_to_duty(1.0) == 100
    assert pump.speed_to_duty(4.0) == 150
    assert pump.speed_to_duty(9.0) == 255


def test_pump_curve_validates():
    with pytest.raises(ValueError):
        PumpCurve(speeds=(5.0, 3.0), duties=(1, 2))
    with pytest.raises(ValueError):
        PumpCurve(speeds=(5.0,), duties=(1, 2))


def test_protocol_round_trip_and_validation():
    cmd = Command(1500, 1200, 255)
    assert cmd.encode() == b'C 1500 1200 255\n'
    assert decode(cmd.encode()) == cmd
    with pytest.raises(ValueError):
        Command(5000, 1500, 0)
    with pytest.raises(ValueError):
        decode(b'X 1 2 3\n')
