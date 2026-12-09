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
colcon build --symlink-install   # nothing else running while building
source install/setup.bash                          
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

## Set parameters live

Live = applies immediately. Restart = only read when the node starts (edit
`turret.yaml` or `camera.py` instead). `ros2 param set` is lost on restart: copy good
values into `turret.yaml`. Floats need a decimal point (`1.0`, not `1`).

| Node | Command | Live? |
|---|---|---|
| control_loop | `ros2 param set /control_loop elevation_kp 0.9` | Live |
| control_loop | `ros2 param set /control_loop elevation_ki 0.0` | Live |
| control_loop | `ros2 param set /control_loop elevation_kd 0.05` | Live |
| control_loop | `ros2 param set /control_loop base_kp 10.0` | Live |
| control_loop | `ros2 param set /control_loop base_ki 0.0` | Live |
| control_loop | `ros2 param set /control_loop base_kd 0.5` | Live |
| control_loop | `ros2 param set /control_loop max_base_speed 1.0` | Live |
| control_loop | `ros2 param set /control_loop aim_tolerance_deg 1.0` | Live |
| control_loop | `ros2 param set /control_loop target_timeout 0.5` | Live |
| control_loop | `ros2 param set /control_loop stop_rate 10.0` | Restart |
| control_loop | `ros2 param set /control_loop fire_enabled true` | Live |
| control_loop | `ros2 param set /control_loop fire_tolerance_deg 2.0` | Live |
| control_loop | `ros2 param set /control_loop fire_hold_time 0.3` | Live |
| control_loop | `ros2 param set /control_loop fire_duration_ms 20` | Live |
| control_loop | `ros2 param set /control_loop fire_cooldown 2.0` | Live |
| control_loop | `ros2 param set /control_loop ballistics_enabled true` | Live |
| control_loop | `ros2 param set /control_loop launch_speed 8.0` | Live |
| control_loop | `ros2 param set /control_loop gravity 9.81` | Live |
| control_loop | `ros2 param set /control_loop elevation_timeout 0.5` | Live |
| control_loop | `ros2 param set /control_loop nozzle_offset "[0.03, 0.0, 0.03]"` | Live |
| control_loop | `ros2 param set /control_loop patrol_enabled false` | Live |
| control_loop | `ros2 param set /control_loop scan_speed 0.3` | Live |
| control_loop | `ros2 param set /control_loop scan_pass_time 8.0` | Live |
| control_loop | `ros2 param set /control_loop scan_reverse true` | Live |
| control_loop | `ros2 param set /control_loop scan_elevations_deg "[0.0, 20.0]"` | Live |
| control_loop | `ros2 param set /control_loop scan_max_elevation_step_deg 2.0` | Live |
| control_loop | `ros2 param set /control_loop scan_start_delay 5.0` | Live |
| perception | `ros2 param set /perception mode aruco` | Live |
| perception | `ros2 param set /perception aruco_dictionary DICT_5X5_50` | Live |
| perception | `ros2 param set /perception marker_size 0.150` | Live |
| perception | `ros2 param set /perception target_id -1` | Live |
| perception | `ros2 param set /perception hsv_lower "[0, 120, 70]"` | Live |
| perception | `ros2 param set /perception hsv_upper "[10, 255, 255]"` | Live |
| perception | `ros2 param set /perception min_area 200.0` | Live |
| perception | `ros2 param set /perception object_width 0.10` | Live |
| perception | `ros2 param set /perception min_confidence 0.3` | Live |
| perception | `ros2 param set /perception depth_scale 0.001` | Live |
| perception | `ros2 param set /perception max_depth_age 0.2` | Live |
| perception | `ros2 param set /perception camera_xyz "[0.0, 0.0, 0.0]"` | Live |
| perception | `ros2 param set /perception camera_rpy_deg "[0.0, 0.0, 0.0]"` | Live |
| perception | `ros2 param set /perception publish_debug_image true` | Live |
| perception | `ros2 param set /perception image_topic /camera/camera/color/image_raw` | Restart |
| perception | `ros2 param set /perception camera_info_topic /camera/camera/color/camera_info` | Restart |
| perception | `ros2 param set /perception depth_topic /camera/camera/aligned_depth_to_color/image_raw` | Restart |
| camera | `ros2 param set /camera/camera rgb_camera.enable_auto_exposure false` | Live |
| camera | `ros2 param set /camera/camera rgb_camera.exposure 35` | Live |
| camera | `ros2 param set /camera/camera rgb_camera.gain 128` | Live |
| camera | `ros2 param set /camera/camera rgb_camera.brightness 30` | Live |
| camera | `ros2 param set /camera/camera rgb_camera.gamma 400` | Live |
| serial_bridge | `ros2 param set /serial_bridge port /dev/ttyACM0` | Restart |
| serial_bridge | `ros2 param set /serial_bridge baud 115200` | Restart |
| serial_bridge | `ros2 param set /serial_bridge reconnect_period 1.0` | Restart |
| serial_bridge | `ros2 param set /serial_bridge read_period 0.02` | Restart |
| serial_bridge | `ros2 param set /serial_bridge level_pitch_deg 115.0` | Live |
| web_view | `ros2 param set /web_view max_rate 10.0` | Restart |
| web_view | `ros2 param set /web_view jpeg_quality 70` | Restart |
| web_view | `ros2 param set /web_view port 8080` | Restart |
| web_view | `ros2 param set /web_view image_topic /turret/debug_image` | Restart |

Run the air pump (service, not a parameter; `duration_ms: 0` stops it):
`ros2 service call /turret/pump turret_interfaces/srv/Pump "{duration_ms: 10000}"`

See current values: `ros2 param list /control_loop`, `ros2 param get /control_loop base_kp`,
`ros2 param dump /control_loop`.

## Calibrate launch speed (projectile motion)

The gun aims above the target by a lead angle computed from the distance, the gun's tilt
(`/turret/elevation`) and `launch_speed`. Find `launch_speed` by test shots:

1. Run steps 1-5. Check `level_pitch_deg`: with the gun level, the Arduino's
   `OK pitch=` value should equal it (115 by default).
2. Tag at a known distance (start at 2 m), roughly level with the nozzle.
3. `ros2 param set /control_loop ballistics_enabled true`. The control loop logs
   `shot: distance ... lead ... v ...` every second. Check the distance is right.
4. `ros2 param set /control_loop fire_enabled true`. It fires once on target.
5. **Overshoot = launch_speed too low, raise it. Undershoot = too high, lower it.**
   Change it live, e.g. `ros2 param set /control_loop launch_speed 6.5`. Fire ~3 shots
   per value and go by the average.
6. Confirm at 1 m and 3 m with the same value, then copy it into `turret.yaml`.

`target out of range` in the log: launch_speed is too low for that distance, raise it.
`no fresh /turret/elevation`: the serial bridge isn't running (or isn't connected).

## Flash the Arduino (on the Pi, not in Docker)

Stop the serial bridge first (it holds the port), then:

```bash
scripts/flash.sh control              # compiles + uploads firmware/control
scripts/flash.sh servo_test           # any folder in firmware/
scripts/flash.sh control /dev/ttyUSB0 # other port
```

One-time setup:

```bash
curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh | BINDIR=~/.local/bin sh
arduino-cli core update-index && arduino-cli core install arduino:avr
arduino-cli lib install Servo
sudo usermod -aG dialout $USER   # log out and back in (check with `groups`)
```

## Patrol (scan for a target)

With no target in view for `target_timeout` + `scan_start_delay` seconds, the control
loop scans: the base turns one pass at a time, reversing after each pass, and the gun
steps through `scan_elevations_deg` (one angle per pass). It logs
`scanning: pass N, turning left, gun to +20 deg`. Seeing a tag ends the scan.

1. Pick `scan_speed`: the slowest speed that turns the base smoothly. Too fast blurs
   the camera and it scans past tags.
2. Time one full turn at that speed and set `scan_pass_time` to it, so each pass covers
   360 deg. Shorter = it only sweeps part of the circle.
3. Turn it off while working on the turret: `ros2 param set /control_loop patrol_enabled false`.

## Stop

1. **Ctrl+C** in each terminal (Ctrl+] for the monitor).
2. `docker compose -f docker/compose.yaml down`

## Troubleshooting

| Problem | Fix |
|---|---|
| Pi stops responding, LED solid red | It shut down (usually power). Unplug USB devices, press the power button, then check `vcgencmd get_throttled` (`0x0` = OK) |
| Frozen SSH terminal | Press Enter, then `~.` |
| `cannot open /dev/ttyACM0` | Wrong port or unplugged: `ls /dev/ttyACM* /dev/ttyUSB*` |
| Upload fails: `port busy` / `not in sync` / `permission denied` | Stop the serial bridge; check `groups` includes `dialout` |
| No lines in the monitor | Baud must be 115200 in the firmware; Arduino resets ~2 s after a port opens |
| `undefined symbol` / old messages | `rm -rf build install log`, rebuild |
| A shell can't find a package | `source install/setup.bash` |
| Tune live | `ros2 param set /control_loop base_kd 0.5` (also `elevation_kp/ki/kd`, `base_kp/ki`) |
