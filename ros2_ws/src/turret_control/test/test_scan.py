import pytest

from turret_control.scan import ScanConfig, Scanner


def scanner_at(start=100.0):
    s = Scanner()
    s.reset(start)
    return s


CFG = ScanConfig(speed=0.3, pass_time=8.0, reverse=True, elevations_deg=[0.0, 20.0],
                 max_elevation_step_deg=2.0, start_delay=1.0)


def test_holds_still_during_start_delay():
    c = scanner_at().step(100.5, CFG, 0.0)
    assert c.base_speed == 0.0 and c.delta_elevation_deg == 0.0


def test_first_pass_turns_left_at_scan_speed():
    c = scanner_at().step(102.0, CFG, 0.0)
    assert c.base_speed == pytest.approx(0.3)


def test_reverses_every_pass():
    s = scanner_at()
    assert s.step(101.0 + 4.0, CFG, 0.0).base_speed > 0    # pass 0
    assert s.step(101.0 + 12.0, CFG, 20.0).base_speed < 0  # pass 1
    assert s.step(101.0 + 20.0, CFG, 0.0).base_speed > 0   # pass 2


def test_spin_mode_keeps_one_direction():
    cfg = ScanConfig(speed=0.3, pass_time=8.0, reverse=False, start_delay=1.0)
    s = scanner_at()
    assert s.step(101.0 + 12.0, cfg, None).base_speed > 0


def test_elevation_moves_toward_each_pass_goal_in_small_steps():
    s = scanner_at()
    # pass 1 wants +20 deg; gun is at 0 -> one step of +2
    assert s.step(101.0 + 9.0, CFG, 0.0).delta_elevation_deg == pytest.approx(2.0)
    # nearly there -> just the remainder
    assert s.step(101.0 + 9.0, CFG, 19.5).delta_elevation_deg == pytest.approx(0.5)
    # pass 2 wants 0 deg again; gun at 20 -> step down
    assert s.step(101.0 + 17.0, CFG, 20.0).delta_elevation_deg == pytest.approx(-2.0)


def test_no_elevation_reading_leaves_the_gun_alone():
    assert scanner_at().step(103.0, CFG, None).delta_elevation_deg == 0.0


def test_elevation_list_repeats():
    s = scanner_at()
    cfg = ScanConfig(pass_time=1.0, elevations_deg=[-10.0, 15.0], start_delay=0.0)
    s.reset(0.0)
    goals = []
    for n in range(4):
        goals.append(s.step(n + 0.5, cfg, 0.0).delta_elevation_deg)
    assert goals == [pytest.approx(-2.0), pytest.approx(2.0), pytest.approx(-2.0), pytest.approx(2.0)]


def test_reset_restarts_from_the_first_pass():
    s = scanner_at(0.0)
    assert s.step(10.0, CFG, 0.0).base_speed < 0   # pass 1
    s.reset(10.0)
    assert s.step(12.0, CFG, 0.0).base_speed > 0   # fresh pass 0


def test_default_spins_one_way_and_still_changes_elevation():
    cfg = ScanConfig(pass_time=8.0, start_delay=0.0)  # defaults otherwise
    s = Scanner()
    s.reset(0.0)
    passes = [s.step(t, cfg, 0.0) for t in (4.0, 12.0, 20.0)]
    assert all(c.base_speed > 0 for c in passes)
    assert passes[1].delta_elevation_deg > 0   # second turn: gun goes up to +20
