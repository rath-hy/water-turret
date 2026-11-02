"""Pump duty -> launch speed curve from test shots.

For a few pump duties (e.g. 150, 200, 255), fire at a known elevation and
measure where the water lands. Write one row per shot to a CSV:

    # duty, elevation_deg, landing_distance_m, nozzle_height_m
    150, 30, 1.21, 0.32
    150, 30, 1.18, 0.32
    255, 30, 3.05, 0.32

landing_distance = horizontal distance from the nozzle tip to the splash;
nozzle_height = nozzle tip height above the surface it lands on.
Easiest way to fire at an exact duty: with ROS stopped, open the Arduino
Serial Monitor and send "C 1500 <elev_us> <duty>" (the watchdog ends the
burst after 0.5 s; resend to keep it going).

    ros2 run turret_calibration fit_pump --csv shots.csv
"""

import argparse
import csv

from turret_calibration.fitting import fit_pump_curve


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--csv', required=True)
    args = parser.parse_args()

    samples = []
    with open(args.csv) as f:
        for row in csv.reader(f):
            if not row or row[0].strip().startswith('#'):
                continue
            duty, elev, dist, height = (float(v) for v in row[:4])
            samples.append((int(duty), elev, dist, height))

    speeds, duties, spread = fit_pump_curve(samples)
    for v, d in zip(speeds, duties):
        print(f'duty {d:3d} -> {v:.2f} m/s  (±{spread[d]:.2f})')
    print('\nhardware:\n  ros__parameters:')
    print(f'    pump_speeds: [{", ".join(f"{v:.2f}" for v in speeds)}]')
    print(f'    pump_duties: [{", ".join(str(d) for d in duties)}]')
    print('planning:\n  ros__parameters:')
    print(f'    min_speed: {speeds[0]:.2f}\n    max_speed: {speeds[-1]:.2f}')
