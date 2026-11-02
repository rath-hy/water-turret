"""Joint commands -> actuator signals. Pure Python, no ROS.

Every number here is a calibration value that comes from ROS parameters
(config/turret.yaml), so hooking up real hardware means measuring a few
numbers, not editing code.

  * Elevation: standard 180° hobby servo, position control.
        servo_deg = zero_deg + direction * elevation_deg
        pulse_us  = min_us + servo_deg / range_deg * (max_us - min_us)
  * Base: 360° *continuous* servo, which is SPEED control: 1500 µs-ish = stop,
    further from stop = faster. Most have a deadband around stop where they
    don't move at all, so nonzero commands jump past it.
  * Pump: PWM duty 0-255 through a MOSFET/motor driver. The duty <-> launch
    speed curve is measured (turret_calibration fit_pump) and interpolated.
"""

from dataclasses import dataclass
import math
from typing import Sequence


def _clamp(value, low, high):
    return max(low, min(high, value))


@dataclass(frozen=True)
class PositionServo:
    min_us: int = 500           # pulse at servo 0°
    max_us: int = 2500          # pulse at servo range_deg
    range_deg: float = 180.0
    zero_deg: float = 90.0      # servo angle when the barrel is horizontal
    direction: int = 1          # +1 or -1: which way is "up"
    limit_min_deg: float = 0.0  # mechanical stops, in servo degrees
    limit_max_deg: float = 180.0

    def angle_to_us(self, joint_rad: float) -> int:
        servo_deg = self.zero_deg + self.direction * math.degrees(joint_rad)
        servo_deg = _clamp(servo_deg, max(0.0, self.limit_min_deg),
                           min(self.range_deg, self.limit_max_deg))
        return round(self.min_us + servo_deg / self.range_deg * (self.max_us - self.min_us))


@dataclass(frozen=True)
class ContinuousServo:
    stop_us: int = 1500     # pulse where it stands still (trim with the servo's pot)
    span_us: int = 500      # stop -> full speed
    deadband_us: int = 30   # smallest offset that actually moves it
    direction: int = 1      # +1 if a longer pulse turns CCW (left)

    def speed_to_us(self, speed: float) -> int:
        speed = _clamp(speed, -1.0, 1.0) * self.direction
        if abs(speed) < 1e-3:
            return self.stop_us
        offset = self.deadband_us + abs(speed) * (self.span_us - self.deadband_us)
        return round(self.stop_us + math.copysign(offset, speed))


@dataclass(frozen=True)
class PumpCurve:
    """Measured launch speed (m/s) for each pump duty (0-255), ascending."""

    speeds: Sequence[float] = (3.0, 6.0)
    duties: Sequence[int] = (128, 255)

    def __post_init__(self):
        if len(self.speeds) != len(self.duties) or not self.speeds:
            raise ValueError('pump curve needs matching, non-empty speeds and duties')
        if list(self.speeds) != sorted(self.speeds):
            raise ValueError('pump curve speeds must be ascending')

    def speed_to_duty(self, speed: float) -> int:
        """Piecewise-linear interpolation, clamped to the measured range."""
        if speed <= 0.0:
            return 0
        s, d = self.speeds, self.duties
        if speed <= s[0]:
            return int(d[0])
        if speed >= s[-1]:
            return int(d[-1])
        for i in range(1, len(s)):
            if speed <= s[i]:
                f = (speed - s[i - 1]) / (s[i] - s[i - 1])
                return round(d[i - 1] + f * (d[i] - d[i - 1]))
        return int(d[-1])  # unreachable
