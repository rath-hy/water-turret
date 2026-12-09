from turret_serial.protocol import format_command, format_fire, format_pump, parse_pitch


def test_format():
    assert format_command(2.5, -0.3) == b'C 2.50 -0.300\n'


def test_stop():
    assert format_command(0.0, 0.0) == b'C 0.00 0.000\n'


def test_one_line_ascii():
    line = format_command(-12.345, 1.0)
    assert line.endswith(b'\n') and line.count(b'\n') == 1
    line.decode('ascii')


def test_fire():
    assert format_fire(500) == b'F 500\n'


def test_pump():
    assert format_pump(10000) == b'P 10000\n'


def test_parse_pitch():
    assert parse_pitch('OK pitch=117.5 yaw_us=1430') == 117.5
    assert parse_pitch('OK pitch=90 yaw_us=1460\r') == 90.0


def test_parse_pitch_ignores_other_lines():
    for line in ('IN C 1.00 0.000', 'WATCHDOG stop', 'SHOT 500', 'control ready', 'ERR bad'):
        assert parse_pitch(line) is None
