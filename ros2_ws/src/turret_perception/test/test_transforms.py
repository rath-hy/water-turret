import math

import numpy as np
import pytest

from turret_perception.transforms import (
    CameraMount, deproject, matrix_to_quaternion, matrix_to_rpy, rpy_to_matrix)


def test_rpy_round_trip():
    for rpy in [(0.1, -0.2, 0.3), (0.0, 0.0, math.pi / 2), (-1.0, 0.5, -2.0)]:
        assert matrix_to_rpy(rpy_to_matrix(*rpy)) == pytest.approx(rpy)


def test_yaw_rotates_x_into_y():
    assert rpy_to_matrix(0, 0, math.pi / 2) @ [1, 0, 0] == pytest.approx([0, 1, 0])


def test_quaternion_of_yaw():
    q = matrix_to_quaternion(rpy_to_matrix(0, 0, math.pi / 2))
    s = math.sqrt(0.5)
    assert q == pytest.approx((0, 0, s, s))
    # also exercise the trace <= 0 branch (180° turn)
    q = matrix_to_quaternion(rpy_to_matrix(math.pi, 0, 0))
    assert [abs(c) for c in q] == pytest.approx([1, 0, 0, 0], abs=1e-9)


def test_optical_axes_map_to_rep103():
    mount = CameraMount()
    assert mount.optical_to_turret([0, 0, 2]) == pytest.approx([2, 0, 0])    # forward
    assert mount.optical_to_turret([1, 0, 0]) == pytest.approx([0, -1, 0])   # right
    assert mount.optical_to_turret([0, 1, 0]) == pytest.approx([0, 0, -1])   # down


def test_mount_offset_and_tilt():
    # Camera 10 cm above the axis, pitched down 30° (positive pitch = nose down).
    mount = CameraMount([0.0, 0.0, 0.1], [0.0, math.radians(30), 0.0])
    p = mount.optical_to_turret([0, 0, 1.0])   # 1 m straight out of the lens
    assert p == pytest.approx([math.cos(math.radians(30)), 0.0, 0.1 - 0.5])


def test_deproject_center_and_offset():
    K = np.array([[600.0, 0, 320], [0, 600.0, 240], [0, 0, 1]])
    assert deproject(320, 240, 2.0, K) == pytest.approx([0, 0, 2.0])
    assert deproject(380, 240, 2.0, K) == pytest.approx([0.2, 0, 2.0])
