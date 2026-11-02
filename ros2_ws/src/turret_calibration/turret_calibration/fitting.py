"""Calibration math. numpy only, no ROS.

  * fit_rigid_transform: camera -> turret extrinsic from matched points (Kabsch)
  * fit_pump_curve: pump duty -> launch speed from measured landing distances
"""

from collections import defaultdict
import math
from typing import Dict, List, Sequence, Tuple

import numpy as np

from turret_planning.ballistics import GRAVITY, launch_speed_for


def fit_rigid_transform(measured: Sequence[Sequence[float]],
                        true: Sequence[Sequence[float]]) -> Tuple[np.ndarray, np.ndarray, float]:
    """Find R, t minimizing sum |R @ measured_i + t - true_i|^2 (Kabsch / SVD).

    `measured`: target positions as perception reports them with a zero
    extrinsic (i.e. in the camera body frame). `true`: the same targets'
    positions measured by hand in turret_base. Needs >= 3 non-collinear points;
    more points average out measurement error.

    Returns (R, t, rms_error_m).
    """
    A = np.asarray(measured, dtype=float)
    B = np.asarray(true, dtype=float)
    if A.shape != B.shape or A.shape[0] < 3 or A.shape[1] != 3:
        raise ValueError('need >= 3 matched 3D points')
    ca, cb = A.mean(axis=0), B.mean(axis=0)
    H = (A - ca).T @ (B - cb)
    if np.linalg.matrix_rank(H) < 2:
        raise ValueError('points are collinear; spread them out')
    U, _, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))     # guard against a reflection
    R = Vt.T @ np.diag([1.0, 1.0, d]) @ U.T
    t = cb - R @ ca
    residuals = (A @ R.T + t) - B
    rms = float(np.sqrt((residuals ** 2).sum(axis=1).mean()))
    return R, t, rms


def fit_pump_curve(samples: Sequence[Tuple[int, float, float, float]],
                   g: float = GRAVITY) -> Tuple[List[float], List[int], Dict[int, float]]:
    """Launch speed for each pump duty, from test shots.

    Each sample is (duty, elevation_deg, landing_distance_m, nozzle_height_m):
    fire at a known angle, measure how far from the nozzle (horizontally) the
    water lands, and how high the nozzle is above where it lands. Projectile
    motion then gives the launch speed (ballistics.launch_speed_for). Repeated
    shots at the same duty are averaged.

    Returns (speeds, duties) sorted by speed, ready for the hardware node's
    pump_speeds / pump_duties parameters, plus the spread (std dev) per duty.
    """
    by_duty = defaultdict(list)
    for duty, elevation_deg, distance, nozzle_height in samples:
        v = launch_speed_for(distance, -nozzle_height, math.radians(elevation_deg), g)
        if v is None:
            raise ValueError(f'impossible sample: {(duty, elevation_deg, distance, nozzle_height)}')
        by_duty[int(duty)].append(v)
    rows = sorted((float(np.mean(v)), d, float(np.std(v))) for d, v in by_duty.items())
    speeds = [r[0] for r in rows]
    duties = [r[1] for r in rows]
    if duties != sorted(duties):
        raise ValueError('more duty gave less speed; check the measurements')
    return speeds, duties, {r[1]: r[2] for r in rows}
