# Water Turret (C106A Fall 2026)

ROS2 **Humble** workspace in `ros2_ws/`.

## Packages

| Package | Type | Role |
|---|---|---|
| `turret_interfaces` | ament_cmake | Custom messages (`TargetLocation`, `AimCommand`) |
| `turret_common` | ament_python | Shared topic + TF frame names — import these, never hardcode strings |
| `turret_perception` | ament_python | Camera → `TargetLocation` |
| `turret_planning` | ament_python | `TargetLocation` → `AimCommand` (ballistics + kinematics) |
| `turret_patrol` | ament_python | Scan / aim / fire state machine |

## Interfaces

| Topic | Type | Publisher → Subscribers |
|---|---|---|
| `/turret/target` | `turret_interfaces/TargetLocation` | perception → planning, patrol |
| `/turret/aim` | `turret_interfaces/AimCommand` | planning → hardware |
| `/turret/patrol_state` | `std_msgs/String` | patrol → (monitoring) |

Units: meters, radians, m/s. Frames follow REP-103 (+x forward, +y left, +z up);
targets are published in `turret_base`.

## Modularity rules

1. **One job per package.** Packages talk only through the messages/topics above.
2. **Logic is ROS-free.** Math, detection, and state-machine code live in plain
   Python modules (e.g. `turret_planning/ballistics.py`) that never import `rclpy`.
   The `*_node.py` file is a thin wrapper: read params, subscribe, call the logic,
   publish. Logic gets unit-tested with plain `pytest`, no ROS needed.
3. **No magic numbers.** Hardware values (servo PWM ranges, camera extrinsic,
   pressure↔velocity curve) are ROS parameters loaded from `config/*.yaml`.
4. **Names come from `turret_common`** (`topics.TARGET`, `frames.TURRET_BASE`, ...).

## Build & run

On the Pi / Ubuntu 22.04:

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 run turret_planning planning_node
colcon test && colcon test-result --verbose
```

On a Mac (no native ROS), use Docker:

```bash
docker run --rm -it -v "$PWD/ros2_ws/src":/ws/src ros:humble bash
# then inside: cd /ws && source /opt/ros/humble/setup.bash && colcon build
```

Fake a target to exercise the pipeline:

```bash
ros2 topic pub --once /turret/target turret_interfaces/msg/TargetLocation \
  "{header: {frame_id: turret_base}, position: {x: 2.0, y: 0.5, z: 0.3}, confidence: 0.9}"
```
