"""The serial line format the Arduino understands. Plain Python, no ROS.

One ASCII line per command, 115200 baud:

    C <delta_elevation_deg> <base_speed>\\n        e.g.  C 2.50 -0.300
    F <ms>\\n                                      e.g.  F 500   (shoot)
    P <ms>\\n                                      e.g.  P 10000 (run pump, P 0 = stop)

Values are passed through unchanged; the Arduino does all conversion.
"""


def format_command(delta_elevation_deg: float, base_speed: float) -> bytes:
    return f'C {delta_elevation_deg:.2f} {base_speed:.3f}\n'.encode('ascii')


def format_fire(ms: int) -> bytes:
    return f'F {int(ms)}\n'.encode('ascii')


def format_pump(ms: int) -> bytes:
    return f'P {int(ms)}\n'.encode('ascii')
