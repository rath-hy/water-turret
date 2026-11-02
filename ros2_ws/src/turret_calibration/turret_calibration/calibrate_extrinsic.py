"""Camera -> turret_base extrinsic from a few tag placements.

1. Run perception with a ZERO extrinsic, so it reports positions in the
   camera's own frame:
       ros2 run turret_perception perception_node --ros-args \\
           -p camera_xyz:="[0.0, 0.0, 0.0]" -p camera_rpy_deg:="[0.0, 0.0, 0.0]"
2. Run this tool:   ros2 run turret_calibration calibrate_extrinsic
3. Put the ArUco tag somewhere in view, measure its center by hand in
   turret_base (x forward from the azimuth axis, y left, z up, meters), press
   Enter, type the measurement. Repeat for 4+ spread-out positions
   (different distances, left/right, up/down), then type 'done'.
4. Copy the printed camera_xyz / camera_rpy_deg into config/turret.yaml.

Offline:  calibrate_extrinsic --csv points.csv   (mx,my,mz,tx,ty,tz per row)
"""

import argparse
import csv
import math
import threading
import time

import numpy as np

from turret_calibration.fitting import fit_rigid_transform
from turret_perception.transforms import matrix_to_rpy


def report(measured, true):
    R, t, rms = fit_rigid_transform(measured, true)
    rpy = [math.degrees(a) for a in matrix_to_rpy(R)]
    print(f'\nfit from {len(measured)} points, RMS error {rms * 100:.1f} cm')
    if rms > 0.03:
        print('  (that is high: re-measure, or check the tag size / intrinsics)')
    print('\nperception:\n  ros__parameters:')
    print(f'    camera_xyz: [{t[0]:.4f}, {t[1]:.4f}, {t[2]:.4f}]')
    print(f'    camera_rpy_deg: [{rpy[0]:.2f}, {rpy[1]:.2f}, {rpy[2]:.2f}]')


def run_offline(path):
    measured, true = [], []
    with open(path) as f:
        for row in csv.reader(f):
            if not row or row[0].strip().startswith('#'):
                continue
            values = [float(v) for v in row]
            measured.append(values[:3])
            true.append(values[3:6])
    report(measured, true)


def run_live():
    import rclpy
    from rclpy.node import Node

    from turret_common import topics
    from turret_interfaces.msg import TargetLocation

    class Recorder(Node):
        def __init__(self):
            super().__init__('calibrate_extrinsic')
            self.samples = []   # (wall time, xyz)
            self.lock = threading.Lock()
            self.create_subscription(TargetLocation, topics.TARGET, self.on_target, 10)

        def on_target(self, msg):
            with self.lock:
                self.samples.append((time.monotonic(), (msg.position.x, msg.position.y,
                                                        msg.position.z)))
                self.samples = self.samples[-200:]

        def average(self, window=1.0):
            now = time.monotonic()
            with self.lock:
                recent = [p for t, p in self.samples if now - t <= window]
            return np.mean(recent, axis=0) if len(recent) >= 5 else None

    rclpy.init()
    node = Recorder()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    measured, true = [], []
    print(__doc__)
    try:
        while True:
            cmd = input(f'[{len(measured)} points] place the tag, Enter to capture '
                        "(or 'done'): ").strip().lower()
            if cmd == 'done':
                break
            m = node.average()
            if m is None:
                print('  not seeing the tag steadily; is perception running?')
                continue
            print(f'  camera frame: {m[0]:.3f} {m[1]:.3f} {m[2]:.3f}')
            try:
                t = [float(v) for v in input('  true x y z in turret_base (m): ').split()]
            except ValueError:
                t = []
            if len(t) != 3:
                print('  need three numbers; point discarded')
                continue
            measured.append(list(m))
            true.append(t)
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        rclpy.try_shutdown()
    if len(measured) >= 3:
        report(measured, true)
    else:
        print('need at least 3 points')


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--csv', help='offline: rows of mx,my,mz,tx,ty,tz')
    args, _ = parser.parse_known_args()
    if args.csv:
        run_offline(args.csv)
    else:
        run_live()
