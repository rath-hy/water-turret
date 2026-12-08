"""Aiming math for the control loop. Plain Python, no ROS.

The camera is fixed to the gun tip, so the target's position in the camera frame
is already the aiming error. Frame: x forward, y left, z up (meters).
"""

import math
from dataclasses import dataclass


@dataclass
class AngleError:
    yaw: float    # radians, + = target is to the left
    pitch: float  # radians, + = target is above


@dataclass
class Command:
    delta_elevation_deg: float  # + = gun up
    base_speed: float           # -1.0 (right) .. 1.0 (left), 0 = stop


STOP = Command(delta_elevation_deg=0.0, base_speed=0.0)


def angle_error(x: float, y: float, z: float) -> AngleError:
    """How far the gun must turn to point at a target at (x, y, z)."""
    yaw = math.atan2(y, x)
    pitch = math.atan2(z, math.hypot(x, y))
    return AngleError(yaw=yaw, pitch=pitch)


def compute_command(error: AngleError, elevation_pid: 'PID', base_pid: 'PID', dt: float,
                    tolerance_rad: float) -> Command:
    """Turn an angle error into a relative command, one PID per axis.

    elevation_pid: input = pitch error in degrees, output = delta elevation in degrees
        for this command. The Arduino adds the deltas up, so kp already acts like
        integral control here: keep elevation ki at 0 unless you have a reason.
    base_pid: input = yaw error in radians, output = base speed (-1..1). Set its
        output_limit to the max base speed.
    dt: seconds since the previous command (from the message stamps).
    tolerance_rad: errors smaller than this are treated as zero (on target).
    """
    pitch = 0.0 if abs(error.pitch) < tolerance_rad else error.pitch
    yaw = 0.0 if abs(error.yaw) < tolerance_rad else error.yaw

    delta_elevation_deg = elevation_pid.update(math.degrees(pitch), dt)
    base_speed = base_pid.update(yaw, dt)
    return Command(delta_elevation_deg=delta_elevation_deg, base_speed=base_speed)


class PID:
    """PID controller for one axis.

        pid = PID(kp=1.0, ki=0.0, kd=0.1, output_limit=0.5)
        out = pid.update(error, dt)     # dt = seconds since the last update
        pid.reset()                     # e.g. when the target is lost

    output_limit: output is clamped to [-output_limit, output_limit]; None = no clamp.
    d_smoothing: 0..1, low-pass filter on the derivative (0 = raw, 0.7 = smooth).
        Camera error jitters frame to frame and a raw derivative amplifies it.
    Anti-windup: the integral only grows while the output isn't saturated.
    """

    def __init__(self, kp: float, ki: float = 0.0, kd: float = 0.0,
                 output_limit: float | None = None, d_smoothing: float = 0.7):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_limit = output_limit
        self.d_smoothing = d_smoothing
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.previous_error = None
        self.derivative = 0.0

    def update(self, error: float, dt: float) -> float:
        if dt <= 0.0:
            dt = 1e-3  # duplicate/out-of-order stamps: avoid divide by zero

        # Derivative (skipped on the first update: no previous error yet).
        if self.previous_error is not None:
            raw = (error - self.previous_error) / dt
            self.derivative = self.d_smoothing * self.derivative + (1.0 - self.d_smoothing) * raw
        self.previous_error = error

        new_integral = self.integral + error * dt
        output = self.kp * error + self.ki * new_integral + self.kd * self.derivative

        if self.output_limit is not None and abs(output) > self.output_limit:
            output = math.copysign(self.output_limit, output)
            # Saturated: only let the integral move if it pulls back toward the limit.
            if error * self.integral < 0:
                self.integral = new_integral
        else:
            self.integral = new_integral
        return output


class FireGate:
    """Decides when to shoot. Plain Python, no ROS.

        gate = FireGate()
        if gate.update(error, now, tolerance_rad, hold_time, cooldown):
            shoot()
        gate.reset()          # when the target is lost

    Fires when both yaw and pitch errors have stayed under tolerance_rad for
    hold_time seconds (so it doesn't shoot while swinging past the target) and at
    least cooldown seconds have passed since the last shot. `now` is in seconds.
    """

    def __init__(self):
        self.last_shot = None
        self.reset()

    def reset(self):
        """Forget the on-target timer (the cooldown is kept)."""
        self.on_target_since = None

    def update(self, error: AngleError, now: float, tolerance_rad: float,
               hold_time: float, cooldown: float) -> bool:
        if abs(error.yaw) > tolerance_rad or abs(error.pitch) > tolerance_rad:
            self.on_target_since = None
            return False
        if self.on_target_since is None:
            self.on_target_since = now
        if now - self.on_target_since < hold_time:
            return False
        if self.last_shot is not None and now - self.last_shot < cooldown:
            return False
        self.last_shot = now
        return True
