from turret_serial.protocol import format_command, format_fire, format_pump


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
