import pytest

from turret_patrol.state_machine import Aim, PatrolConfig, PatrolStateMachine, State

CFG = PatrolConfig(scan_speed=0.3, scan_elevation=0.1, kp=1.0, max_track_speed=0.5,
                   aim_tolerance=0.02, settle_time=0.5, target_timeout=1.0,
                   fire_duration=0.5, cooldown=2.0, armed=True)
ON_TARGET = Aim(azimuth=0.0, elevation=0.3, launch_speed=5.0, reachable=True)


def run(sm, t0, t1, dt=0.05, aim=None):
    """Step from t0 to t1, feeding `aim` every step if given; return outputs."""
    outs, t = [], t0
    while t < t1 - 1e-9:
        if aim is not None:
            sm.update_aim(aim, t)
        outs.append(sm.step(t))
        t += dt
    return outs


def test_scans_when_nothing_seen():
    sm = PatrolStateMachine(CFG)
    out = sm.step(0.0)
    assert out.state == State.SCANNING
    assert out.base_speed == pytest.approx(0.3)
    assert out.elevation == pytest.approx(0.1)
    assert out.fire is None


def test_sweep_reverses_direction():
    sm = PatrolStateMachine(PatrolConfig(scan_speed=0.3, sweep_period=2.0))
    assert sm.step(1.0).base_speed > 0
    assert sm.step(3.0).base_speed < 0
    assert sm.step(5.0).base_speed > 0


def test_tracks_toward_target_with_clamped_speed():
    sm = PatrolStateMachine(CFG)
    sm.update_aim(Aim(0.2, 0.3, 5.0, True), 0.0)
    out = sm.step(0.0)
    assert out.state == State.TRACKING
    assert out.base_speed == pytest.approx(0.2)    # kp * error
    sm.update_aim(Aim(-2.0, 0.3, 5.0, True), 0.1)
    assert sm.step(0.1).base_speed == pytest.approx(-0.5)   # clamped
    assert sm.step(0.1).elevation == pytest.approx(0.3)


def test_full_cycle_fires_once_then_rescans():
    sm = PatrolStateMachine(CFG)
    outs = run(sm, 0.0, 1.0, aim=ON_TARGET)
    fires = [o for o in outs if o.fire is not None]
    assert len(fires) == 1
    assert fires[0].fire.launch_speed == 5.0
    assert fires[0].fire.duration == 0.5
    assert sm.state == State.FIRING
    # Fired at t=0.5: stays still through firing (to 1.0) and cooldown (to 3.0)
    # even though the target is still visible.
    outs = run(sm, 1.0, 2.9, aim=ON_TARGET)
    assert all(o.base_speed == 0.0 and o.fire is None for o in outs)
    assert sm.state == State.COOLDOWN
    # Cooldown over: the old aim is forgotten, back to scanning.
    out = sm.step(3.1)
    assert out.state == State.SCANNING


def test_waits_for_settle_time_before_firing():
    sm = PatrolStateMachine(CFG)
    outs = run(sm, 0.0, 0.45, aim=ON_TARGET)
    assert all(o.fire is None for o in outs)


def test_never_fires_when_disarmed():
    sm = PatrolStateMachine(PatrolConfig(armed=False))
    outs = run(sm, 0.0, 5.0, aim=ON_TARGET)
    assert all(o.fire is None for o in outs)
    assert sm.state == State.TRACKING


def test_never_fires_on_unreachable_target():
    sm = PatrolStateMachine(CFG)
    outs = run(sm, 0.0, 5.0, aim=Aim(0.0, 0.0, 0.0, False))
    assert all(o.fire is None for o in outs)
    assert outs[-1].elevation == pytest.approx(CFG.scan_elevation)   # held


def test_losing_target_returns_to_scanning():
    sm = PatrolStateMachine(CFG)
    sm.update_aim(Aim(0.3, 0.3, 5.0, True), 0.0)
    assert sm.step(0.0).state == State.TRACKING
    assert sm.step(0.9).state == State.TRACKING
    assert sm.step(1.1).state == State.SCANNING


def test_moving_off_target_resets_settle_timer():
    sm = PatrolStateMachine(CFG)
    run(sm, 0.0, 0.4, aim=ON_TARGET)
    run(sm, 0.4, 0.6, aim=Aim(0.1, 0.3, 5.0, True))   # drifted off
    outs = run(sm, 0.6, 1.0, aim=ON_TARGET)            # back on, but < settle_time
    assert all(o.fire is None for o in outs)
