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

## Implementation status (2026-12-04)

**Reset to the camera pipeline.** The first full implementation (perception, planning,
patrol, hardware bridge, simulator, calibration; commit `36b6892`) was stripped back so
the user can rebuild and understand the nodes one at a time. What remains:
`turret_interfaces` (`TargetLocation` only), `turret_common`, `turret_perception`
(`perception_node`, `web_view_node`), `turret_bringup` (`camera_test.launch.py`,
perception-only `turret.yaml`). Arduino firmware was also removed. When re-adding a
node, the old version in git history is a reference, not something to restore wholesale.

Decisions that still hold:

- **The camera is fixed to the gun tip** (2026-12-04), so it tilts with the elevation
  servo and turns with the base. **Aiming is relative visual servoing, no TF:** the
  target's position in the camera frame is the aim error; `control_loop` sends relative
  commands (Δ elevation + base speed) and the Arduino keeps the absolute elevation.
  See `ROS_FLOW.md`.
- **Tuned on hardware (2026-12-09), now the defaults in `turret.yaml`:** projectile motion
  (`ballistics_enabled`, `launch_speed` 9.5 m/s; gun tilt comes from the Arduino's
  `OK pitch=` replies on `/turret/elevation`), `base_ki` 1.0 (the continuous base servo
  has a dead zone and stalled just outside the fire tolerance without it), and patrol
  (`turret_control/scan.py`: the base spins 360 deg freely, one turn = `scan_pass_time`
  24 s at `scan_speed` 0.3, gun steps through `scan_elevations_deg`). `nozzle_offset`
  exists but is 0: the measured ~3 cm forward/up offset is absorbed in the launch speed.
  Best demo distance is 1.5 m; at 2 m shots hit the white edge of the target.
- Pure logic modules never import rclpy; `*_node.py` files are thin wrappers.
- Gotcha: node-specific sections in a params YAML beat global `-p`/launch-dict
  overrides. Launch files merge overrides via `turret_bringup/config.py`.
- **Hardware (2026-11-19): Raspberry Pi 5, 8 GB** + RealSense. The Pi runs Raspberry Pi
  OS Lite 64-bit (advertises `turret.local`); Humble runs in Docker. The Pi 5 wants a
  5 V 5 A supply; on 3 A it caps USB at 600 mA unless `usb_max_current_enable=1`.
- **Docker (simplified 2026-12-04):** one image (`docker/Dockerfile`, no code inside) for
  laptop and Pi; `docker/compose.yaml` mounts `ros2_ws` at `/ws`, starts idle
  (`up -d`, then `exec turret bash`), and nodes are run by hand. Code reaches the Pi
  by `git pull` (HTTPS + token). See `DOCKER_RUNBOOK.md`. Docker Desktop on Windows
  can't see USB, so camera tests run on the Pi.
- The Pi is headless: `web_view_node` serves the camera + target readout on port 8080.
- The user is new to Docker, the Pi and RealSense, and wants short, direct answers.
