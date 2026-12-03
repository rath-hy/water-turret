# Water Turret — Project Context

Context for Claude Code. This is the EECS/ME C106A (Fall 2026) final project.
I ("the user") am the **software lead** and own all the software.

## What we're building

A **two-axis robotic water turret**: it scans for a target, detects it, computes
where to aim and how hard to fire, then shoots a water stream to hit it.

- **Target**: an ArUco tag (primary) or an object of a specific color (HSV).
- **Two axes**: a 360° continuous servo rotates the base (azimuth / horizontal aim),
  a 180° servo sets the elevation (firing angle).
- **Firing**: an air/water pump pushes water out of a syringe/tube nozzle.

## Hardware architecture

- **Main compute**: Raspberry Pi (target: 4GB) running **ROS2 Humble** on Ubuntu 22.04.
  (Fallback if the Pi is delayed: run **Humble in Docker on a Jetson Nano 2GB** — a
  plain `ubuntu:22.04` + `ros-humble-ros-base` container, CPU-only. The Nano has only
  2GB RAM, so the Pi is preferred. Either way, build on Humble so code ports untouched.)
- **Camera**: **Intel RealSense** depth camera. Chosen over the Stereolabs ZED because
  the RealSense computes depth on-camera (no CUDA / no GPU needed), runs on the Pi over
  USB, and matches the Lab 5 pipeline. We need depth because the ballistics
  (firing angle + pressure) require the target's distance, which a mono webcam can't give.
- **Servo control**: **Arduino Uno** driven from the Pi over serial (pyfirmata or a
  simple custom serial protocol). The Arduino does the PWM to the two servos.

## ROS2

- Distro: **Humble** everywhere (Pi, any Jetson container, lab machines) so nodes
  interoperate and code is portable. Packages are **ament_python**; executables are
  registered in `setup.py` `console_scripts`.

## Node design (3 nodes)

1. **Perception node** — subscribes to the RealSense image / point cloud, detects the
   ArUco tag (`cv2.aruco`, `solvePnP`) or an HSV color blob, and publishes the target's
   3D position. Developable now on a laptop webcam / sample images; swap in the
   RealSense topic later.
2. **Planning + kinematics node** — takes the target position and computes the aim:
   - azimuth `= atan2(y, x)` for the base servo
   - elevation angle + required launch speed/pressure via **projectile motion**
     (same physics as HW0, optional drag model)
   - maps aim → servo angles → Arduino commands
3. **Patrol node** — state machine: spin-and-scan → target detected → stop → aim →
   fire → resume scanning. Testable now with mocked "target detected" messages.

## Interfaces

Define the custom messages early (e.g. `TargetLocation.msg`: position x/y/z in turret
frame, dimensions/confidence) and fix topic names, so the three nodes can be built and
unit-tested independently.

## Key engineering principle

**Parameterize every hardware-specific value** — servo PWM min/max, the camera→turret
extrinsic transform, and the pressure↔launch-velocity ballistic curve — as ROS2
parameters / config, NOT hardcoded. Then integrating hardware = measure a few numbers
and plug them in, not write new code.

## Approach: software-first, parallel to the hardware build

Build and unit-test the whole pipeline against synthetic/recorded data, mocks, and an
**RViz visualization** (feed synthetic targets, watch the turret aim) BEFORE the
physical turret exists. Minimal functional system first, then augment.

## Current priorities (parallel to hardware, in order)

1. Workspace + package skeleton + **message/topic definitions** (locks interfaces for teammates)
2. **Ballistics / planning node** (pure math, unit-testable, self-contained)
3. **Kinematics node** (target → servo angles; parameterize extrinsic + PWM ranges)
4. **Perception node** (ArUco / HSV on laptop webcam or sample images)
5. **Patrol state machine** (mocked inputs)
6. **Arduino comms layer + firmware** (test with bare Arduino / breadboard servo)
7. **RViz simulation harness** (synthetic targets → full pipeline, end-to-end de-risk)
8. **Calibration code** (RealSense intrinsics/extrinsics, Lab 6 `calibrate.py` as template) + unit/integration tests

## Conventions / notes

- Test ROS nodes by unit-testing topics, services, and actions (per the proposal).

## Implementation status (2026-11-01)

All 8 priorities have a first implementation. 71 tests pass in Docker (`docker/Dockerfile`).
See README.md for packages, interfaces, and run/calibration steps. Decisions made
along the way (they refine the original design above):

- 4 runtime nodes + a simulator: perception → planning → patrol → **hardware** (Arduino
  bridge). `turret_sim` replaces perception + hardware for testing.
- Patrol is the only node that commands actuators (`/turret/command`); firing is the
  `/turret/fire` service. Patrol starts disarmed (`armed:=true` to fire).
- Custom serial protocol (not pyfirmata): `C <base_us> <elev_us> <duty>`, with a 500 ms
  watchdog in the firmware. All calibration lives on the Pi as parameters.
- The camera is assumed to rotate with the base. The base is a continuous servo
  (speed control), so aiming closes the loop through the camera.
- Pure logic modules never import rclpy; `*_node.py` files are thin wrappers.
- Gotcha: node-specific sections in a params YAML beat global `-p`/launch-dict
  overrides. The launch files merge overrides via `turret_bringup/config.py`, and tests
  use node-scoped `-p node:param:=value`.
- **Hardware in hand (2026-11-19): Raspberry Pi 5, 8 GB**, 256 GB SD card, plus the
  RealSense. Ubuntu 22.04 doesn't support the Pi 5, so the Pi runs Raspberry Pi OS Lite
  64-bit (chosen over Ubuntu Server 24.04 because it advertises `turret.local` out of the
  box) and Humble runs in Docker (`docker/Dockerfile.robot` + `docker/compose.yaml`, set up by
  `scripts/pi5_setup.sh`). The Pi 5 wants a 5 V 5 A supply; on a 3 A supply it caps USB
  at 600 mA unless `usb_max_current_enable=1`.
  Code reaches the Pi via `scripts/push_to_pi.sh` (tar over SSH; the repo is private).
  The Pi is headless: `web_view_node` serves the camera + target readout on port 8080,
  and `camera_test.launch.py` runs camera + perception with a zero extrinsic.
- The user is new to the Pi and RealSense: give exact, step-by-step instructions.
- Still to validate on real hardware: everything marked `MEASURE` in
  `turret_bringup/config/turret.yaml`, plus the RViz config (not yet opened in a GUI).
