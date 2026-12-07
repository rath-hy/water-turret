# Runbook: run the full stack

Camera → perception → control loop → serial bridge → Arduino.
Container setup: [DOCKER_RUNBOOK.md](DOCKER_RUNBOOK.md). Data flow: [ROS_FLOW.md](ROS_FLOW.md).

## Before you start

- **Power:** Pi on the official **5.1 V 5 A** supply. Servos on their **own** 5–6 V supply
  (ground shared with the Arduino), never on the Arduino's 5 V pin.
- **USB:** RealSense in a **blue (USB 3)** port, Arduino in any other port.
- Every terminal below starts with:
  ```bash
  ssh pi@turret.local
  cd ~/water-turret
  docker compose -f docker/compose.yaml exec turret bash
  ```

## 1. Update, start, build (terminal 1)

```bash
ssh pi@turret.local
cd ~/water-turret
git pull
docker compose -f docker/compose.yaml up -d
docker compose -f docker/compose.yaml exec turret bash
```

Inside:

```bash
colcon build --symlink-install --parallel-workers 2   # nothing else running while building
source install/setup.bash
ls /dev/ttyACM* /dev/ttyUSB*                          # find the Arduino's port
```

Build error `failed to create symbolic link`? Run `rm -rf build install log` and build again.

## 2. Camera + perception + web view (terminal 1)

```bash
ros2 launch turret_bringup camera_test.launch.py
```

Check: `http://turret.local:8080` shows the camera and the tag.

## 3. Control loop (terminal 2)

```bash
ros2 run turret_control control_loop_node --ros-args --params-file src/turret_bringup/config/turret.yaml
```

Logs `target found` / `target lost`.

## 4. Serial monitor (built into the bridge)

The bridge reads and logs the Arduino's replies itself (`arduino: ...` lines). It has
to: unread replies fill the buffer and stall the link after ~10 s. Don't run miniterm
at the same time (the two would split the output). To see every `IN`/`OK` line, add
`--log-level serial_bridge:=debug` to the command below.

## 5. Serial bridge (terminal 4)

```bash
ros2 run turret_serial serial_bridge_node --ros-args --params-file src/turret_bringup/config/turret.yaml
```

Logs `connected to /dev/ttyACM0 at 115200 baud`. Different port:
add `-p serial_bridge:port:=/dev/ttyUSB0`. No Arduino: add `-p "serial_bridge:port:=''"` (dry run, logs lines).

## What you should see

| Situation | Serial line |
|---|---|
| No tag | `C 0.00 0.000`, ~10/s |
| Tag left | `base_speed` > 0 |
| Tag right | `base_speed` < 0 |
| Tag above center | `delta` > 0 |
| Tag centered (±1°) | `C 0.00 0.000` |

Watch any topic from another terminal: `ros2 topic echo /turret/target` or `/turret/command`.

## Stop

1. **Ctrl+C** in each terminal (Ctrl+] for the monitor).
2. `docker compose -f docker/compose.yaml down`

## Troubleshooting

| Problem | Fix |
|---|---|
| Pi stops responding, LED solid red | It shut down (usually power). Unplug USB devices, press the power button, then check `vcgencmd get_throttled` (`0x0` = OK) |
| Frozen SSH terminal | Press Enter, then `~.` |
| `cannot open /dev/ttyACM0` | Wrong port or unplugged: `ls /dev/ttyACM* /dev/ttyUSB*` |
| No lines in the monitor | Baud must be 115200 in the firmware; Arduino resets ~2 s after a port opens |
| `undefined symbol` / old messages | `rm -rf build install log`, rebuild |
| A shell can't find a package | `source install/setup.bash` |
| Tune live | `ros2 param set /control_loop base_kd 0.5` (also `elevation_kp/ki/kd`, `base_kp/ki`) |
