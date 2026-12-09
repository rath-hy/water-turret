"""Patrol scan: what the turret does while no target is in view. Plain Python, no ROS.

The base turns at a steady speed, one *pass* at a time. After each pass the gun
moves to the next elevation in the list, so pass 1 looks low, pass 2 looks higher,
and so on, then the list repeats. Set pass_time to how long the base takes to turn
all the way around at scan speed (time it once), and every pass covers 360 deg.

    reverse = True   the base turns back the other way after every pass, so the
                     water tube and the camera cable never wind up (default)
    reverse = False  the base keeps spinning the same way (only with a slip ring
                     or nothing attached that can wind up)

The camera sees about 42 deg vertically, so elevations about 25 deg apart overlap
a little and leave no gaps.

Elevation is driven toward each target with the gun's measured tilt (degrees
above level, /turret/elevation), a few degrees per command. Without that reading
the gun is left where it is.

    scanner = Scanner()
    scanner.reset(now)                      # when the target is lost
    command = scanner.step(now, config, elevation_deg)
"""

from dataclasses import dataclass, field

from turret_control.aiming import STOP, Command


@dataclass
class ScanConfig:
    speed: float = 0.3                 # base speed while scanning, 0..1 (+ = turn left first)
    pass_time: float = 8.0             # s per pass: time one full turn at `speed`
    reverse: bool = True               # turn back after every pass (protects the tube / cables)
    elevations_deg: list = field(default_factory=lambda: [0.0, 20.0])  # gun angle per pass
    max_elevation_step_deg: float = 2.0  # largest elevation change per command
    start_delay: float = 5.0           # s to hold still after losing a target before scanning


class Scanner:

    def __init__(self):
        self.start = 0.0

    def reset(self, now: float):
        """Start a fresh scan (from pass 1) at time `now`, in seconds."""
        self.start = now

    def pass_index(self, now: float, config: ScanConfig) -> int:
        """Which pass the scan is on (0 = first), or -1 while still in the start delay."""
        t = now - self.start - config.start_delay
        if t < 0.0:
            return -1
        if config.pass_time <= 0.0:
            return 0
        return int(t // config.pass_time)

    def step(self, now: float, config: ScanConfig, elevation_deg: float | None) -> Command:
        n = self.pass_index(now, config)
        if n < 0:
            return STOP  # just lost the target: hold still in case it comes right back

        direction = -1.0 if (config.reverse and n % 2 == 1) else 1.0
        speed = max(-1.0, min(1.0, config.speed)) * direction

        delta = 0.0
        if elevation_deg is not None and config.elevations_deg:
            goal = config.elevations_deg[n % len(config.elevations_deg)]
            limit = abs(config.max_elevation_step_deg)
            delta = max(-limit, min(limit, goal - elevation_deg))
        return Command(delta_elevation_deg=delta, base_speed=speed)
