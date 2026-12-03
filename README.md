# Water Turret (C106A Fall 2026)

Two-axis robotic water turret: finds an ArUco tag (or a colored object), aims,
computes the shot with projectile motion, and fires. ROS2 **Humble**.

```
camera ─▶ perception ─TARGET─▶ planning ─AIM─▶ patrol ─COMMAND─▶ hardware ─serial─▶ Arduino
                                                  └──FIRE (srv)──▶┘
```

The simulator (`turret_sim`) replaces the camera, perception, and hardware, so you
can run and test the whole loop with no physical turret.

## Packages (`ros2_ws/src/`)

| Package | What's in it |
|---|---|
| `turret_interfaces` | Messages `TargetLocation`, `AimCommand`, `TurretCommand`; service `Fire` (ament_cmake) |
| `turret_common` | Topic/frame names (`topics.py`, `frames.py`), `Params` helper, `run_node`, test harness |
| `turret_perception` | `detectors.py` (ArUco + HSV), `transforms.py` (camera→turret), `perception_node`, `image_source_node` (webcam/images), `web_view_node` (browser view, port 8080), `make_tag` |
| `turret_planning` | `ballistics.py` (projectile solver, drag), `planner.py` (target→joint angles), `planning_node` |
| `turret_patrol` | `state_machine.py` (scan→track→fire→cooldown), `patrol_node` |
| `turret_hardware` | `actuators.py` (angle/speed→PWM), `protocol.py` (serial format), `hardware_node` |
| `turret_sim` | `world.py` (simulated turret/targets/water), `sim_node` |
| `turret_calibration` | `calibrate_camera`, `calibrate_extrinsic`, `fit_pump` + `fitting.py` |
| `turret_bringup` | `config/turret.yaml`, `sim.launch.py`, `robot.launch.py`, `camera_test.launch.py`, URDF generator, RViz config |

Firmware: `firmware/turret_arduino/turret_arduino.ino`.

## Interfaces

| Topic / service | Type | From → to |
|---|---|---|
| `/turret/target` | `TargetLocation` | perception (or sim) → planning |
| `/turret/aim` | `AimCommand` | planning → patrol |
| `/turret/command` | `TurretCommand` | patrol → hardware (or sim) |
| `/turret/fire` | `Fire` (srv) | patrol → hardware (or sim) |
| `/turret/patrol_state` | `std_msgs/String` | patrol → anyone |
| `/turret/debug_image` | `sensor_msgs/Image` | perception → RViz |
| `/turret/markers` | `MarkerArray` | sim → RViz |
| `/joint_states` | `JointState` | hardware (or sim) → robot_state_publisher |

Units: meters, radians, m/s. Frames follow REP-103 (+x forward, +y left, +z up).

## Design decisions

- **The camera rotates with the base.** Targets are reported in `turret_base`, which
  turns with the base. So `atan2(y, x)` is the *remaining* rotation, and aiming is a
  feedback loop through the camera.
- **The base is speed-controlled.** A 360° continuous servo has no position feedback,
  so patrol drives it with `speed = kp × azimuth_error` and stops it within
  `aim_tolerance`. The azimuth in RViz on the real robot is only dead-reckoned.
- **Choosing the shot.** The solver tries launch speeds across the pump's range. It
  handles the nozzle tip moving as the barrel tilts, and keeps solutions inside the
  elevation limits. It picks the shortest time of flight (fast, flat shots are least
  sensitive to error). Optional quadratic drag uses a numerical refinement.
- **Firing is a service, not a topic field.** It's a deliberate act that returns
  success or failure. Patrol starts **disarmed**; pass `armed:=true` to fire.
- **The Arduino is dumb.** It only applies raw µs/duty values, plus a 500 ms watchdog
  that stops the base and pump if the Pi goes silent. All calibration is ROS
  parameters on the Pi.

## Modularity rules

1. **One job per package.** Packages talk only through the interfaces above.
2. **Logic is ROS-free.** `ballistics.py`, `planner.py`, `state_machine.py`,
   `detectors.py`, `transforms.py`, `actuators.py`, `protocol.py`, `world.py`, and
   `fitting.py` never import `rclpy`. Each `*_node.py` is a thin wrapper: it reads
   params, subscribes, calls the logic, and publishes.
3. **No magic numbers.** Every hardware value is in `turret_bringup/config/turret.yaml`
   (look for `MEASURE`), and can be tuned live with `ros2 param set`.
4. **Names come from `turret_common`** (`topics.AIM`, `frames.TURRET_BASE`, ...).

## Build & test

On the Pi / Ubuntu 22.04 (`sudo apt install python3-opencv python3-serial ros-humble-cv-bridge ros-humble-realsense2-camera`):

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
colcon test && colcon test-result --verbose
```

On a Mac, use the dev image (no RViz inside it):

```bash
docker build -t turret-dev docker/
docker run --rm -it -v "$PWD/ros2_ws/src":/ws/src turret-dev
# inside: colcon build && source install/setup.bash && colcon test
```

### On the Raspberry Pi 5

The Pi 5 can't run Ubuntu 22.04, so the Pi runs **Raspberry Pi OS Lite (64-bit)** and
ROS 2 Humble runs inside Docker (`docker/Dockerfile.robot`, `docker/compose.yaml`).
The container shares the Pi's network and USB (RealSense + Arduino).

1. Flash the SD card with Raspberry Pi Imager: device *Raspberry Pi 5*, OS *Raspberry Pi
   OS (other) → Raspberry Pi OS Lite (64-bit)*. In the customisation step set hostname
   `turret`, username `pi`, your Wi-Fi (not eduroam: use a phone hotspot), and enable SSH.
2. From the Mac: `bash scripts/push_to_pi.sh` (copies the repo, no GitHub login needed).
3. On the Pi (`ssh pi@turret.local`):

```bash
cd ~/water-turret && bash scripts/pi5_setup.sh --usb-max-current && sudo reboot
# after reboot, RealSense in a blue USB 3 port:
docker compose -f docker/compose.yaml run --rm turret \
    ros2 launch turret_bringup camera_test.launch.py
```

4. Open `http://turret.local:8080` on the Mac to see the camera and the measured target
   position. `http://turret.local:8080/tag` shows a tag on a phone.

After changing code on the Mac: `bash scripts/push_to_pi.sh`, then on the Pi
`docker compose -f docker/compose.yaml build` (about 1 minute).

The tests come in three layers:
- pure-logic unit tests
- ROS-level tests: real nodes, topics, and services, in-process (`test_*_node.py`)
- an end-to-end test where the simulated turret has to find a target behind it and hit it (`turret_bringup/test/test_end_to_end.py`)

## Run

```bash
# Simulation: watch it hunt targets in RViz (blue line = water stream)
ros2 launch turret_bringup sim.launch.py

# Real turret (RealSense + Arduino). Disarmed until you say so.
ros2 launch turret_bringup robot.launch.py
ros2 launch turret_bringup robot.launch.py armed:=true

# Perception dev on a laptop webcam, no Arduino
ros2 launch turret_bringup robot.launch.py camera:=webcam dry_run:=true rviz:=true
```

## Bringing up the hardware

1. **Arduino**: flash `firmware/turret_arduino`. In the Serial Monitor (115200 baud,
   Newline), send `C 1500 1500 0` and check the servos respond.
2. **Servos**: find `base_stop_us` (the pulse where the base stands still),
   `base_deadband_us`, `elevation_zero_deg` (barrel level), and the directions. Put
   them in `turret.yaml`.
3. **Pump**: fire test shots, write `shots.csv`, then run
   `ros2 run turret_calibration fit_pump --csv shots.csv` and paste the output into
   `turret.yaml`.
4. **Camera extrinsic**: run `ros2 run turret_calibration calibrate_extrinsic` (it
   prints the steps), then paste `camera_xyz` / `camera_rpy_deg`.
5. **Geometry**: measure `pivot_height` and `nozzle_length`.
6. **Trim**: if shots land consistently off, adjust `azimuth_trim_deg` /
   `elevation_trim_deg` (or `drag_coefficient` if long shots fall short).
