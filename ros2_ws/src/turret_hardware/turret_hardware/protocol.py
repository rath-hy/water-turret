"""Pi <-> Arduino serial protocol. Pure Python, no ROS.

Plain ASCII lines at 115200 baud, so you can test the firmware by typing into
the Arduino IDE's Serial Monitor:

    Pi -> Arduino
      C <base_us> <elev_us> <pump_duty>\\n   set both servos and the pump
      S\\n                                   stop: base to stop_us, pump off

    Arduino -> Pi
      READY\\n            sent once after boot
      ERR <reason>\\n     bad command (it's ignored)

The firmware has a watchdog: if no command arrives for 500 ms it stops the
base and the pump, so a crashed Pi can't leave the turret spinning or spraying.
The Pi resends the current command at a fixed rate to keep it alive.
"""

from dataclasses import dataclass

PULSE_RANGE = (400, 2600)  # µs, sanity bounds; the firmware enforces the same
DUTY_RANGE = (0, 255)

STOP = b'S\n'


@dataclass(frozen=True)
class Command:
    base_us: int
    elevation_us: int
    pump_duty: int

    def __post_init__(self):
        for name in ('base_us', 'elevation_us'):
            if not PULSE_RANGE[0] <= getattr(self, name) <= PULSE_RANGE[1]:
                raise ValueError(f'{name}={getattr(self, name)} outside {PULSE_RANGE}')
        if not DUTY_RANGE[0] <= self.pump_duty <= DUTY_RANGE[1]:
            raise ValueError(f'pump_duty={self.pump_duty} outside {DUTY_RANGE}')

    def encode(self) -> bytes:
        return f'C {self.base_us} {self.elevation_us} {self.pump_duty}\n'.encode('ascii')


def decode(line: bytes) -> Command:
    """Parse a C line (mirror of the firmware's parser; used by tests/fakes)."""
    parts = line.decode('ascii').split()
    if len(parts) != 4 or parts[0] != 'C':
        raise ValueError(f'not a command: {line!r}')
    return Command(int(parts[1]), int(parts[2]), int(parts[3]))
