"""Target detectors. OpenCV + numpy only, no ROS.

Each detector takes a BGR image plus the camera intrinsics (K, D) and returns
a list of Detection, with 3D positions in the camera *optical* frame. The
perception node picks the best one and transforms it into turret_base.

  * ArucoDetector: finds the tag's 4 corners and solves PnP with the known
    tag size, giving full 3D position from a single (even mono) camera.
  * ColorDetector: thresholds in HSV, takes the largest blobs, and gets the
    distance from the aligned depth image if there is one, otherwise from the
    blob's apparent width and the object's known real width (pinhole model).
"""

from dataclasses import dataclass, field
from typing import List, Optional, Sequence

import cv2
import numpy as np

from turret_perception.transforms import deproject


@dataclass
class Detection:
    position: np.ndarray          # optical frame, m
    pixel: tuple                  # (u, v) center
    width: float                  # m
    height: float                 # m
    confidence: float             # 0..1
    marker_id: int = -1           # -1 for color blobs
    outline: np.ndarray = field(default_factory=lambda: np.zeros((0, 2)))  # pixels


def _distortion(D) -> np.ndarray:
    D = np.asarray(D if D is not None else [], dtype=float).ravel()
    return D if D.size else np.zeros(5)


def _undistort_pixel(u, v, K, D):
    """Pixel -> pixel as an ideal (distortion-free) pinhole camera would see it."""
    D = _distortion(D)
    if not np.any(D):
        return u, v
    pt = cv2.undistortPoints(np.array([[[u, v]]], dtype=np.float64), K, D, P=K)
    return float(pt[0, 0, 0]), float(pt[0, 0, 1])


class ArucoDetector:

    def __init__(self, dictionary: str = 'DICT_5X5_50', marker_size: float = 0.150,
                 target_id: int = -1):
        if not hasattr(cv2, 'aruco'):
            raise RuntimeError('cv2.aruco missing: install opencv-contrib-python '
                               '(or Ubuntu python3-opencv)')
        aruco = cv2.aruco
        self.dictionary = aruco.getPredefinedDictionary(getattr(aruco, dictionary))
        self.marker_size = marker_size
        self.target_id = target_id
        # OpenCV changed the ArUco API in 4.7; support both.
        if hasattr(aruco, 'ArucoDetector'):
            detector = aruco.ArucoDetector(self.dictionary, aruco.DetectorParameters())
            self._detect = detector.detectMarkers
        else:
            params = aruco.DetectorParameters_create()
            self._detect = lambda gray: aruco.detectMarkers(
                gray, self.dictionary, parameters=params)
        h = marker_size / 2.0
        # Corner order required by SOLVEPNP_IPPE_SQUARE: TL, TR, BR, BL.
        self._object_points = np.array(
            [[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]])

    def detect(self, image: np.ndarray, K: np.ndarray, D=None,
               depth: Optional[np.ndarray] = None) -> List[Detection]:
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
        corners, ids, _ = self._detect(gray)
        if ids is None:
            return []
        detections = []
        for marker_corners, marker_id in zip(corners, ids.ravel()):
            if self.target_id >= 0 and marker_id != self.target_id:
                continue
            pts = marker_corners.reshape(4, 2).astype(np.float64)
            ok, _rvec, tvec = cv2.solvePnP(self._object_points, pts, K, _distortion(D),
                                           flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok:
                continue
            center = pts.mean(axis=0)
            detections.append(Detection(
                position=tvec.ravel(), pixel=(float(center[0]), float(center[1])),
                width=self.marker_size, height=self.marker_size, confidence=1.0,
                marker_id=int(marker_id), outline=pts))
        return detections


class ColorDetector:

    def __init__(self, hsv_lower: Sequence[int] = (0, 120, 70),
                 hsv_upper: Sequence[int] = (10, 255, 255),
                 min_area: float = 200.0, object_width: float = 0.10,
                 max_detections: int = 3):
        self.lower = np.array(hsv_lower, dtype=np.uint8)
        self.upper = np.array(hsv_upper, dtype=np.uint8)
        self.min_area = min_area
        self.object_width = object_width
        self.max_detections = max_detections
        self._kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

    def mask(self, image: np.ndarray) -> np.ndarray:
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        if self.lower[0] <= self.upper[0]:
            mask = cv2.inRange(hsv, self.lower, self.upper)
        else:
            # Hue wraps around (red sits at both 0 and 179): lower=(170,..), upper=(10,..)
            hi = np.array([179, self.upper[1], self.upper[2]], dtype=np.uint8)
            lo = np.array([0, self.lower[1], self.lower[2]], dtype=np.uint8)
            mask = cv2.inRange(hsv, self.lower, hi) | cv2.inRange(hsv, lo, self.upper)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self._kernel)
        return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._kernel)

    def detect(self, image: np.ndarray, K: np.ndarray, D=None,
               depth: Optional[np.ndarray] = None) -> List[Detection]:
        """`depth`, if given, is in meters and aligned pixel-for-pixel to `image`."""
        mask = self.mask(image)
        contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
        contours = sorted(contours, key=cv2.contourArea, reverse=True)
        fx, fy = K[0, 0], K[1, 1]
        detections = []
        for contour in contours[:self.max_detections]:
            area = cv2.contourArea(contour)
            if area < self.min_area:
                break
            x, y, w, h = cv2.boundingRect(contour)
            m = cv2.moments(contour)
            u, v = m['m10'] / m['m00'], m['m01'] / m['m00']

            z = self._depth_in_blob(depth, mask, x, y, w, h)
            if z is None:
                z = fx * self.object_width / w   # pinhole: size shrinks with distance
            u_ideal, v_ideal = _undistort_pixel(u, v, K, D)
            detections.append(Detection(
                position=deproject(u_ideal, v_ideal, z, K), pixel=(u, v),
                width=w * z / fx, height=h * z / fy,
                confidence=float(min(1.0, area / float(w * h))),
                outline=contour.reshape(-1, 2).astype(np.float64)))
        return detections

    @staticmethod
    def _depth_in_blob(depth, mask, x, y, w, h) -> Optional[float]:
        """Median depth over the blob's pixels, ignoring holes (0 / NaN)."""
        if depth is None or depth.shape[:2] != mask.shape[:2]:
            return None
        region = depth[y:y + h, x:x + w][mask[y:y + h, x:x + w] > 0]
        region = region[np.isfinite(region) & (region > 0)]
        return float(np.median(region)) if region.size else None


def make_detector(mode: str, **kwargs):
    """Factory so the node can switch detectors from a parameter."""
    if mode == 'aruco':
        return ArucoDetector(kwargs['dictionary'], kwargs['marker_size'], kwargs['target_id'])
    if mode == 'color':
        return ColorDetector(kwargs['hsv_lower'], kwargs['hsv_upper'],
                             kwargs['min_area'], kwargs['object_width'])
    raise ValueError(f"unknown detector mode '{mode}' (use 'aruco' or 'color')")


def best_detection(detections: List[Detection]) -> Optional[Detection]:
    """Most confident; ties go to the nearest."""
    if not detections:
        return None
    return max(detections, key=lambda d: (round(d.confidence, 2), -d.position[2]))


def draw_detections(image: np.ndarray, detections: List[Detection],
                    chosen: Optional[Detection] = None) -> np.ndarray:
    out = image.copy()
    for d in detections:
        color = (0, 255, 0) if d is chosen else (0, 200, 255)
        if len(d.outline):
            cv2.polylines(out, [d.outline.astype(np.int32)], True, color, 2)
        u, v = int(d.pixel[0]), int(d.pixel[1])
        cv2.drawMarker(out, (u, v), color, cv2.MARKER_CROSS, 16, 2)
        label = f'{d.position[2]:.2f} m'
        if d.marker_id >= 0:
            label = f'id {d.marker_id}  ' + label
        cv2.putText(out, label, (u + 10, v - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
    return out
