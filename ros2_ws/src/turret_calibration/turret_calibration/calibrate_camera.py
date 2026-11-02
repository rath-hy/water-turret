"""Camera intrinsics from chessboard photos (for webcams; the RealSense ships
with factory intrinsics and doesn't need this).

    ros2 run turret_calibration calibrate_camera --images ~/calib_pics \\
        --cols 9 --rows 6 --square 0.025 --output webcam.yaml

--cols/--rows count INNER corners. Take 15-30 photos with the board at
different distances, tilts, and positions covering the whole frame. Then use
the YAML with image_source_node's camera_info_file parameter.
"""

import argparse
import glob
import os

import cv2
import numpy as np

from turret_perception.camera_info import save_intrinsics


def find_corners(images, pattern):
    """Yields (image_size, refined corner pixels) for each photo where the board is found."""
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3)
    for path in images:
        gray = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
        if gray is None:
            continue
        found, corners = cv2.findChessboardCorners(gray, pattern)
        print(f'{"ok  " if found else "MISS"} {os.path.basename(path)}')
        if found:
            corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
            yield gray.shape[::-1], corners


def calibrate(images, pattern, square):
    board = np.zeros((pattern[0] * pattern[1], 3), np.float32)
    board[:, :2] = np.mgrid[0:pattern[0], 0:pattern[1]].T.reshape(-1, 2) * square
    object_points, image_points, size = [], [], None
    for size, corners in find_corners(images, pattern):
        object_points.append(board)
        image_points.append(corners)
    if len(image_points) < 5:
        raise SystemExit(f'only {len(image_points)} usable photos; need at least 5')
    rms, K, D, _, _ = cv2.calibrateCamera(object_points, image_points, size, None, None)
    return size, K, D, rms, len(image_points)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--images', required=True, help='folder of chessboard photos')
    parser.add_argument('--cols', type=int, default=9, help='inner corners per row')
    parser.add_argument('--rows', type=int, default=6, help='inner corners per column')
    parser.add_argument('--square', type=float, default=0.025, help='square size, m')
    parser.add_argument('--output', default='camera_intrinsics.yaml')
    args = parser.parse_args()

    images = sorted(glob.glob(os.path.join(os.path.expanduser(args.images), '*')))
    (w, h), K, D, rms, n = calibrate(images, (args.cols, args.rows), args.square)
    save_intrinsics(args.output, w, h, K, D)
    print(f'\nused {n} photos, reprojection RMS = {rms:.3f} px (good: < 0.5)')
    print(f'fx={K[0, 0]:.1f} fy={K[1, 1]:.1f} cx={K[0, 2]:.1f} cy={K[1, 2]:.1f}')
    print(f'wrote {args.output}')
