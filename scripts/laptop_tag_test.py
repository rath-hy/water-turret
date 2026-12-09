"""ArUco position test with the RealSense plugged straight into a laptop (Mac or Windows).

No ROS, no Docker, no Pi. It reuses the project's own detector
(turret_perception/detectors.py) and frame conversion (transforms.py) - the
same math the Pi runs.

Two ways to read the camera:
  * realsense: the official RealSense Python driver (pyrealsense2). Gives the
    camera's factory calibration, so distances match the Pi. Windows/Linux
    only - there is no pip package for macOS.
  * webcam: the RealSense color camera read as an ordinary webcam. Works
    everywhere, but the focal length is estimated from the D435i's field of
    view (69.4 deg across a 16:9 image), so distances can be off by a few %.
--source auto (the default) uses realsense when the driver and camera are
found, otherwise webcam.

Setup, once (Mac):
    python3 -m venv ~/turret-venv
    ~/turret-venv/bin/pip install opencv-contrib-python numpy
Setup, once (Windows, PowerShell, Python 3.11 or 3.12 from python.org):
    py -m venv $HOME\\turret-venv
    & $HOME\\turret-venv\\Scripts\\pip install opencv-contrib-python numpy pyrealsense2

Run (from the water-turret folder):
    <venv python> scripts/laptop_tag_test.py --target-id 15
    <venv python> scripts/laptop_tag_test.py --list                  # webcam mode: find the index
    <venv python> scripts/laptop_tag_test.py --source webcam --camera 1

Position is printed in the camera's body frame (REP-103), same as camera_test
on the Pi: x = straight out of the lens, y = left, z = up, in meters.
Press q in the video window to quit.
"""

import argparse
import math
import os
import sys
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'ros2_ws', 'src', 'turret_perception'))

from turret_perception.detectors import ArucoDetector, best_detection, draw_detections  # noqa: E402
from turret_perception.transforms import OPTICAL_TO_BODY  # noqa: E402


def capture_backend():
    if sys.platform == 'darwin':
        return cv2.CAP_AVFOUNDATION
    if sys.platform.startswith('win'):
        return cv2.CAP_DSHOW
    return cv2.CAP_ANY


def list_cameras(max_index=5):
    print('Trying camera indexes 0..%d (the laptop\'s own camera is usually 0):' % (max_index - 1))
    for i in range(max_index):
        cap = cv2.VideoCapture(i, capture_backend())
        ok, frame = cap.read() if cap.isOpened() else (False, None)
        if ok:
            h, w = frame.shape[:2]
            print(f'  {i}: works, {w}x{h}')
            cv2.imshow(f'camera {i} - wait', frame)
            cv2.waitKey(1500)
            cv2.destroyAllWindows()
        else:
            print(f'  {i}: nothing')
        cap.release()
    print('Pick the index whose preview showed the RealSense view, then pass --camera N.')


def estimated_intrinsics(width, height, hfov_deg, fx_override):
    """Pinhole K for a centered principal point."""
    if fx_override:
        fx = fx_override
    else:
        # The 69.4 deg spec is for the full 16:9 sensor. 4:3 modes are a center
        # crop, so scale the focal length from the width a 16:9 frame would have.
        full_width = height * 16.0 / 9.0 if width / height < 1.7 else width
        fx = (full_width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
    return np.array([[fx, 0.0, width / 2.0],
                     [0.0, fx, height / 2.0],
                     [0.0, 0.0, 1.0]])


class RealSenseSource:
    """Color frames + factory intrinsics through pyrealsense2."""

    def __init__(self, width, height):
        import pyrealsense2 as rs
        self.pipeline = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.color, width, height, rs.format.bgr8, 30)
        profile = self.pipeline.start(cfg)
        intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self.K = np.array([[intr.fx, 0.0, intr.ppx], [0.0, intr.fy, intr.ppy], [0.0, 0.0, 1.0]])
        self.D = np.array(intr.coeffs, dtype=float)
        self.label = f'RealSense driver, {intr.width}x{intr.height}, fx = {intr.fx:.0f} px (factory)'

    def read(self):
        try:
            frames = self.pipeline.wait_for_frames(2000)
        except RuntimeError:
            return False, None
        color = frames.get_color_frame()
        return (True, np.asanyarray(color.get_data()).copy()) if color else (False, None)

    def release(self):
        self.pipeline.stop()


class WebcamSource:
    """The RealSense color camera as a plain webcam, with estimated intrinsics."""

    def __init__(self, index, width, height, hfov, fx):
        self.cap = cv2.VideoCapture(index, capture_backend())
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        ok, frame = self.cap.read()
        if not ok:
            raise RuntimeError(
                f'Camera {index} gave no picture. Run with --list to find the RealSense. '
                'Mac: allow camera access for Terminal in System Settings > Privacy & Security > Camera. '
                'Windows: Settings > Privacy & security > Camera > let desktop apps access your camera.')
        h, w = frame.shape[:2]
        self.K = estimated_intrinsics(w, h, hfov, fx)
        self.D = None
        self.label = f'webcam {index}, {w}x{h}, fx = {self.K[0, 0]:.0f} px (estimated)'

    def read(self):
        return self.cap.read()

    def release(self):
        self.cap.release()


def open_source(args):
    if args.source in ('auto', 'realsense'):
        try:
            return RealSenseSource(args.width, args.height)
        except ImportError:
            reason = 'pyrealsense2 is not installed (there is no macOS version; fine on Mac)'
        except RuntimeError as e:
            reason = f'the RealSense driver could not start the camera: {e}'
        if args.source == 'realsense':
            sys.exit(f'--source realsense failed: {reason}')
        print(f'Using webcam mode: {reason}.')
    return WebcamSource(args.camera, args.width, args.height, args.hfov, args.fx)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--list', action='store_true', help='find which webcam index is the RealSense')
    p.add_argument('--source', choices=('auto', 'realsense', 'webcam'), default='auto')
    p.add_argument('--camera', type=int, default=1, help='webcam index (default 1)')
    p.add_argument('--target-id', type=int, default=15, help='tag id to track, -1 = any (default 15)')
    p.add_argument('--marker-size', type=float, default=0.150,
                   help='black square edge in meters (default 0.150)')
    p.add_argument('--dictionary', default='DICT_5X5_50')
    p.add_argument('--width', type=int, default=1280)
    p.add_argument('--height', type=int, default=720)
    p.add_argument('--hfov', type=float, default=69.4, help='webcam mode: horizontal field of view, deg')
    p.add_argument('--fx', type=float, default=0.0, help='webcam mode: focal length in px (overrides --hfov)')
    args = p.parse_args()

    if args.list:
        list_cameras()
        return

    try:
        source = open_source(args)
    except RuntimeError as e:
        sys.exit(str(e))
    print(f'{source.label}. Tracking id {args.target_id}, marker {args.marker_size * 1000:.0f} mm. '
          'Press q in the video window to quit.')

    detector = ArucoDetector(args.dictionary, args.marker_size, args.target_id)
    last_print = 0.0
    try:
        while True:
            ok, frame = source.read()
            if not ok:
                print('Lost the camera picture (cable?). Stopping.')
                break
            detections = detector.detect(frame, source.K, source.D)
            chosen = best_detection(detections)
            view = draw_detections(frame, detections, chosen)
            if chosen is not None:
                x, y, z = OPTICAL_TO_BODY @ chosen.position
                dist = float(np.linalg.norm(chosen.position))
                text = f'x {x:+.3f}  y {y:+.3f}  z {z:+.3f} m   dist {dist:.3f} m'
                if time.time() - last_print > 0.5:
                    print(text)
                    last_print = time.time()
            else:
                text = f'no tag {args.target_id if args.target_id >= 0 else ""} in view'
            cv2.rectangle(view, (0, 0), (view.shape[1], 40), (0, 0, 0), -1)
            cv2.putText(view, text, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
            cv2.imshow('turret tag test (q to quit)', view)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
    finally:
        source.release()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
