"""The serial line format the Arduino understands. Plain Python, no ROS.

One ASCII line per command, 115200 baud:

    C <delta_elevation_deg> <base_speed>\\n        e.g.  C 2.50 -0.300
    F <ms>\\n                                      e.g.  F 500   (shoot)
    P <ms>\\n                                      e.g.  P 10000 (run pump, P 0 = stop)

Values are passed through unchanged; the Arduino does all conversion.

The Arduino answers every C line with its new absolute pitch servo angle:

    OK pitch=<deg> yaw_us=<us>                     e.g.  OK pitch=117.5 yaw_us=1430

parse_pitch() reads that, so the Pi knows how far the gun is tilted.
"""

import re

_PITCH = re.compile(r'^OK pitch=(-?\d+(?:\.\d+)?)')


def format_command(delta_elevation_deg: float, base_speed: float) -> bytes:
    return f'C {delta_elevation_deg:.2f} {base_speed:.3f}\n'.encode('ascii')


def format_fire(ms: int) -> bytes:
    return f'F {int(ms)}\n'.encode('ascii')


def format_pump(ms: int) -> bytes:
    return f'P {int(ms)}\n'.encode('ascii')


def parse_pitch(line: str) -> float | None:
    """Pitch servo angle (deg) from an Arduino 'OK pitch=...' reply, else None."""
    match = _PITCH.match(line.strip())
    return float(match.group(1)) if match else None
