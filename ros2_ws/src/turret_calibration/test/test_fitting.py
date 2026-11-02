import math

import numpy as np
import pytest

from turret_calibration.fitting import fit_pump_curve, fit_rigid_transform
from turret_perception.transforms import matrix_to_rpy, rpy_to_matrix
from turret_planning.ballistics import height_at_distance


def test_rigid_transform_recovers_known_pose():
    R_true = rpy_to_matrix(0.02, math.radians(15), -0.1)
    t_true = np.array([0.05, -0.01, 0.15])
    rng = np.random.default_rng(0)
    true = rng.uniform([0.5, -1, -0.3], [3, 1, 0.5], size=(6, 3))
    measured = (true - t_true) @ R_true   # inverse transform: R^T (p - t)
    measured += rng.normal(0, 0.002, measured.shape)  # 2 mm measurement noise
    R, t, rms = fit_rigid_transform(measured, true)
    assert matrix_to_rpy(R) == pytest.approx(matrix_to_rpy(R_true), abs=0.01)
    assert t == pytest.approx(t_true, abs=0.01)
    assert rms < 0.01


def test_rigid_transform_rejects_bad_input():
    with pytest.raises(ValueError):
        fit_rigid_transform([[0, 0, 0], [1, 0, 0]], [[0, 0, 0], [1, 0, 0]])
    line = [[0, 0, 0], [1, 0, 0], [2, 0, 0]]
    with pytest.raises(ValueError):
        fit_rigid_transform(line, line)


def landing_distance(v, elevation_deg, nozzle_height):
    """Where a shot really lands (simulated), to fake measurements."""
    lo, hi = 0.01, 20.0
    for _ in range(60):
        mid = (lo + hi) / 2
        hit = height_at_distance(v, math.radians(elevation_deg), mid)
        if hit is not None and hit[0] > -nozzle_height:
            lo = mid
        else:
            hi = mid
    return lo


def test_pump_curve_from_simulated_shots():
    truth = {150: 3.5, 200: 4.6, 255: 5.8}
    samples = [(d, e, landing_distance(v, e, 0.3), 0.3)
               for d, v in truth.items() for e in (20.0, 35.0)]
    speeds, duties, spread = fit_pump_curve(samples)
    assert duties == [150, 200, 255]
    assert speeds == pytest.approx([3.5, 4.6, 5.8], abs=0.02)
    assert all(s < 0.02 for s in spread.values())


def test_pump_curve_rejects_non_monotonic():
    samples = [(100, 30.0, landing_distance(5.0, 30.0, 0.3), 0.3),
               (200, 30.0, landing_distance(4.0, 30.0, 0.3), 0.3)]
    with pytest.raises(ValueError):
        fit_pump_curve(samples)
