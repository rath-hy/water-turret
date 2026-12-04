# Water Turret (C106A Fall 2026)

Two-axis robotic water turret: finds an ArUco tag (or a colored object), aims,
computes the shot with projectile motion, and fires. ROS 2 **Humble**.

**Current state:** camera pipeline + control loop + serial bridge. The Arduino firmware and the rest
are being rebuilt one node at a time (the earlier full version is in
git history at commit `36b6892`).

```
RealSense ─▶ perception_node ─/turret/target─▶ control_loop_node ─/turret/command─▶ serial_bridge_node ─USB─▶ Arduino (firmware next)
                    └─/turret/debug_image─▶ web_view_node ─▶ browser :8080
```

## Packages (`ros2_ws/src/`)

| Package | What's in it |
|---|---|
| `turret_interfaces` | Messages `TargetLocation`, `TurretCommand` (ament_cmake) |
| `turret_common` | Topic and frame names (`topics.py`, `frames.py`), `Params` helper and `run_node` (`node_utils.py`) |
| `turret_perception` | `detectors.py` (ArUco + HSV), `transforms.py` (camera → turret), `web_view.py`; nodes `perception_node`, `web_view_node`, plus `make_tag` |
| `turret_control` | `aiming.py` (angle error + command math); node `control_loop_node` |
| `turret_serial` | `protocol.py` (serial line format); node `serial_bridge_node` |
| `turret_bringup` | `config/turret.yaml`, `launch/camera_test.launch.py`, `camera.py` (starts the RealSense), `config.py` (param overrides) |

## Interfaces

| Topic | Type | From → to |
|---|---|---|
| `/turret/target` | `TargetLocation` | perception → control_loop, web view |
| `/turret/command` | `TurretCommand` | control_loop → serial_bridge → Arduino |
| `/turret/debug_image` | `sensor_msgs/Image` | perception → web view |

Units: meters, radians. Frames follow REP-103 (+x forward, +y left, +z up).

## Rules

1. **Logic is ROS-free.** `detectors.py`, `transforms.py`, `web_view.py` never import
   `rclpy`. Each `*_node.py` is a thin wrapper.
2. **No magic numbers.** Hardware values live in `turret_bringup/config/turret.yaml`
   (look for `MEASURE`).
3. **Names come from `turret_common`** (`topics.TARGET`, `frames.TURRET_BASE`, ...).

## Run

See [DOCKER_RUNBOOK.md](DOCKER_RUNBOOK.md) for the container. Inside it:

```bash
colcon build --symlink-install && source install/setup.bash
ros2 launch turret_bringup camera_test.launch.py      # on the Pi, RealSense plugged in
colcon test && colcon test-result --verbose
```

Then open `http://turret.local:8080`. Positions are measured from the camera:
x = forward, y = left, z = up.
