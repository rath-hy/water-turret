"""Patrol state machine. Pure Python, no ROS: feed it aims and times, it
returns actuator commands. The node just wires it to topics and a timer.

    SCANNING --target seen--> TRACKING --on target for settle_time--> FIRING
       ^                         |                                       |
       |<----target lost---------+                                 fire_duration
       |                                                                 v
       +<--------------------------cooldown------------------------- COOLDOWN

The base is a continuous servo (speed control, no position feedback), and the
camera turns with it. So TRACKING is a feedback loop on the camera: the aim's
azimuth is the remaining angle to the target, and base speed = kp * azimuth.
When the error is inside the tolerance, the base stops.
"""

from dataclasses import dataclass
import enum
import math
from typing import Optional


class State(enum.Enum):
    SCANNING = 'SCANNING'
    TRACKING = 'TRACKING'
    FIRING = 'FIRING'
    COOLDOWN = 'COOLDOWN'


@dataclass(frozen=True)
class PatrolConfig:
    scan_speed: float = 0.3          # normalized base speed while scanning
    sweep_period: float = 0.0        # s between scan direction flips; 0 = spin
    scan_elevation: float = 0.0      # rad, barrel angle while scanning
    kp: float = 1.0                  # base speed per rad of azimuth error
    max_track_speed: float = 0.5     # normalized
    aim_tolerance: float = math.radians(2.0)
    settle_time: float = 0.5         # s on target before firing
    target_timeout: float = 1.0      # s without an aim -> target lost
    fire_duration: float = 0.5       # s
    cooldown: float = 2.0            # s after firing
    armed: bool = False              # False = go through the motions, never fire


@dataclass(frozen=True)
class Aim:
    """The parts of an AimCommand the state machine needs."""

    azimuth: float
    elevation: float
    launch_speed: float
    reachable: bool


@dataclass(frozen=True)
class FireRequest:
    launch_speed: float
    duration: float


@dataclass(frozen=True)
class Output:
    state: State
    base_speed: float
    elevation: float
    fire: Optional[FireRequest] = None   # set on the single step that fires


def _clamp(value, limit):
    return max(-limit, min(limit, value))


class PatrolStateMachine:

    def __init__(self, config: PatrolConfig, now: float = 0.0):
        self.config = config
        self.state = State.SCANNING
        self.state_since = now
        self.aim: Optional[Aim] = None
        self.aim_time = -math.inf
        self.on_target_since: Optional[float] = None
        self.elevation = config.scan_elevation
        self.scan_start = now

    def update_aim(self, aim: Aim, now: float):
        self.aim = aim
        self.aim_time = now

    def _target_visible(self, now):
        return self.aim is not None and now - self.aim_time <= self.config.target_timeout

    def _go(self, state, now):
        self.state = state
        self.state_since = now
        self.on_target_since = None
        if state == State.SCANNING:
            self.scan_start = now

    def step(self, now: float) -> Output:
        cfg = self.config
        elapsed = now - self.state_since

        if self.state == State.SCANNING:
            if self._target_visible(now):
                self._go(State.TRACKING, now)
                return self.step(now)
            self.elevation = cfg.scan_elevation
            speed = cfg.scan_speed
            if cfg.sweep_period > 0.0:
                # Flip direction every sweep_period so tubes/wires don't wind up.
                if int((now - self.scan_start) / cfg.sweep_period) % 2 == 1:
                    speed = -speed
            return Output(self.state, speed, self.elevation)

        if self.state == State.TRACKING:
            if not self._target_visible(now):
                self._go(State.SCANNING, now)
                return self.step(now)
            aim = self.aim
            if aim.reachable:
                self.elevation = aim.elevation
            if abs(aim.azimuth) <= cfg.aim_tolerance:
                speed = 0.0
                if aim.reachable:
                    if self.on_target_since is None:
                        self.on_target_since = now
                    if cfg.armed and now - self.on_target_since >= cfg.settle_time:
                        self._go(State.FIRING, now)
                        return Output(self.state, 0.0, self.elevation,
                                      FireRequest(aim.launch_speed, cfg.fire_duration))
            else:
                speed = _clamp(cfg.kp * aim.azimuth, cfg.max_track_speed)
                self.on_target_since = None
            return Output(self.state, speed, self.elevation)

        if self.state == State.FIRING:
            if elapsed >= cfg.fire_duration:
                self._go(State.COOLDOWN, now)
            return Output(self.state, 0.0, self.elevation)

        # COOLDOWN
        if elapsed >= cfg.cooldown:
            self.aim = None  # require a fresh detection before engaging again
            self._go(State.SCANNING, now)
            return self.step(now)
        return Output(self.state, 0.0, self.elevation)
