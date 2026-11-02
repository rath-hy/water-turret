import cv2
import numpy as np
import pytest

from turret_perception.detectors import (
    ArucoDetector, ColorDetector, best_detection, draw_detections, make_detector)

K = np.array([[600.0, 0, 320], [0, 600.0, 240], [0, 0, 1]])
W, H = 640, 480


def aruco_image(marker_id=7, side_px=60, center=(380, 240)):
    aruco = cv2.aruco
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
    if hasattr(aruco, 'generateImageMarker'):
        marker = aruco.generateImageMarker(dictionary, marker_id, side_px)
    else:
        marker = aruco.drawMarker(dictionary, marker_id, side_px)
    img = np.full((H, W, 3), 255, np.uint8)
    x0, y0 = center[0] - side_px // 2, center[1] - side_px // 2
    img[y0:y0 + side_px, x0:x0 + side_px] = marker[..., None]
    return img


def test_aruco_pose_from_single_image():
    # 10 cm marker drawn 60 px wide with f = 600 px -> 1.0 m away,
    # centered 60 px right of the principal point -> 0.1 m to the right.
    dets = ArucoDetector('DICT_4X4_50', 0.10).detect(aruco_image(), K)
    assert len(dets) == 1
    d = dets[0]
    assert d.marker_id == 7
    assert d.position == pytest.approx([0.1, 0.0, 1.0], abs=0.03)
    assert d.pixel == pytest.approx((380, 240), abs=1.5)


def test_aruco_target_id_filter():
    assert ArucoDetector('DICT_4X4_50', 0.10, target_id=3).detect(aruco_image(7), K) == []


def test_aruco_nothing_in_blank_image():
    blank = np.full((H, W, 3), 255, np.uint8)
    assert ArucoDetector().detect(blank, K) == []


def red_disc(center=(200, 240), radius=30):
    img = np.full((H, W, 3), 40, np.uint8)
    cv2.circle(img, center, radius, (0, 0, 255), -1)   # BGR red
    return img


def test_color_distance_from_known_size():
    det = ColorDetector((0, 120, 70), (10, 255, 255), object_width=0.10)
    dets = det.detect(red_disc(), K)
    assert len(dets) == 1
    # 10 cm object ~61 px wide at f = 600 -> ~0.98 m; 120 px left of center.
    z = dets[0].position[2]
    assert z == pytest.approx(0.98, rel=0.05)
    assert dets[0].position[0] == pytest.approx(-120 / 600 * z, abs=0.01)


def test_color_uses_depth_when_available():
    depth = np.full((H, W), 2.0, np.float32)
    depth[::7, ::7] = 0.0   # holes, like a real depth image
    dets = ColorDetector((0, 120, 70), (10, 255, 255)).detect(red_disc(), K, depth=depth)
    assert dets[0].position[2] == pytest.approx(2.0)
    assert dets[0].width == pytest.approx(61 * 2.0 / 600, rel=0.05)


def test_color_hue_wraparound_for_red():
    img = np.full((H, W, 3), 40, np.uint8)
    cv2.circle(img, (320, 240), 30, (40, 0, 255), -1)   # slightly purple-red, hue ~175
    assert ColorDetector((170, 120, 70), (10, 255, 255)).detect(img, K)
    assert not ColorDetector((0, 120, 70), (10, 255, 255)).detect(img, K)


def test_color_ignores_small_blobs():
    assert ColorDetector(min_area=5000.0).detect(red_disc(), K) == []


def test_factory_best_and_draw():
    det = make_detector('color', hsv_lower=(0, 120, 70), hsv_upper=(10, 255, 255),
                        min_area=200.0, object_width=0.1)
    dets = det.detect(red_disc(), K)
    chosen = best_detection(dets)
    assert chosen is dets[0]
    assert best_detection([]) is None
    assert draw_detections(red_disc(), dets, chosen).shape == (H, W, 3)
    with pytest.raises(ValueError):
        make_detector('lidar')
