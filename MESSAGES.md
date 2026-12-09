# Messages

Every message type on the arrows in [ROS_FLOW.md](ROS_FLOW.md). *Planned* = not implemented yet.

## Custom (`turret_interfaces`)

### `turret_interfaces/msg/TargetLocation`

Topic: `/turret/target`. Published by `perception` only while a target is seen.

```
std_msgs/Header header
    builtin_interfaces/Time stamp   # when the camera frame was captured
    string frame_id                 # always "turret_base"

uint8 SOURCE_ARUCO = 0
uint8 SOURCE_COLOR = 1
uint8 source                        # how it was detected

int32 marker_id                     # ArUco tag ID, -1 for a color blob

geometry_msgs/Point position        # target center, meters
    float64 x                       # forward
    float64 y                       # left
    float64 z                       # up

float32 width                       # target size, meters (0.0 if unknown)
float32 height
float32 confidence                  # 0.0 to 1.0
```

### `turret_interfaces/msg/TurretCommand`

Topic: `/turret/command`. Published by `control_loop`, forwarded as-is by `serial_bridge`.
Relative: the Arduino adds `delta_elevation_deg` to its current angle.

```
std_msgs/Header header
    builtin_interfaces/Time stamp   # when the command was made

float32 delta_elevation_deg         # change in gun angle, degrees, + = up
float32 base_speed                  # base rotation, -1.0 (full right) to 1.0 (full left), 0 = stop
```

## Standard, our topics

### `std_msgs/msg/Float32` on `/turret/elevation`

Published by `serial_bridge` every time the Arduino replies `OK pitch=<deg>` (so about as
often as commands go out). `data` = gun elevation in **degrees above level**, + = up:
`pitch - level_pitch_deg`. In a dry run the bridge adds up the commanded deltas itself.
Read by `control_loop` for projectile motion.

```
float32 data                        # degrees above level
```

## Internal (inside a node, not on a topic)

### `AngleError`

Returned by `angle_error()` in `turret_control/aiming.py`. A plain Python value, not a
ROS message. Input is the target's `geometry_msgs/Point` (`TargetLocation.position`).

```
float yaw      # radians, atan2(y, x), + = target is left
float pitch    # radians, atan2(z, hypot(x, y)), + = target is above
```

### `Shot`

Returned by `ballistic_error()` in `turret_control/aiming.py` (None = out of range).

```
AngleError error      # pitch = launch angle - gun elevation (what the PID drives to 0)
float distance        # horizontal distance to the target, m
float height          # target height above the nozzle, m
float launch_angle    # rad above level
float lead            # rad: how far above the line of sight the gun points
```

## Serial (Pi → Arduino)

### Command line

Sent by `serial_bridge` for every `TurretCommand`. One ASCII line, 115200 baud:

```
C <delta_elevation_deg> <base_speed>      (ends with a newline)

example:  C 2.50 -0.300       (2 and 3 decimals)
```

Arduino side (`firmware/control/control.ino`): adds `delta_elevation_deg` to its stored
pitch, clamps it to 70–160°, and maps `base_speed` to the yaw servo's pulse
(1460 µs ± 100). It stops yaw if no line arrives for 500 ms (watchdog). It replies
`OK pitch=<deg> yaw_us=<us>` to each line.

## Browser

`web_view` serves `http://<pi>:8080`: an MJPEG video stream of `/turret/debug_image` and a
JSON status with the latest target (`x`, `y`, `z`, `marker_id`, `confidence`).

## Standard ROS

### `sensor_msgs/msg/Image`

Topics:
- `/camera/camera/color/image_raw`: encoding `rgb8`, 640×480
- `/camera/camera/aligned_depth_to_color/image_raw`: encoding `16UC1`, millimeters, 0 = no reading
- `/turret/debug_image`: encoding `bgr8`, annotated with detections

```
std_msgs/Header header      # stamp + camera frame id
uint32 height               # rows, pixels
uint32 width                # columns, pixels
string encoding             # pixel format, e.g. rgb8, bgr8, 16UC1
uint8 is_bigendian
uint32 step                 # bytes per row
uint8[] data                # pixels, row by row
```

### `sensor_msgs/msg/CameraInfo`

Topic: `/camera/camera/color/camera_info`. Lens calibration for the color image.

```
std_msgs/Header header
uint32 height
uint32 width
string distortion_model     # e.g. plumb_bob
float64[] d                 # distortion coefficients
float64[9] k                # 3x3 intrinsic matrix [fx 0 cx; 0 fy cy; 0 0 1]
float64[9] r                # rectification (identity for a mono camera)
float64[12] p               # 3x4 projection matrix
uint32 binning_x
uint32 binning_y
sensor_msgs/RegionOfInterest roi
```

### `tf2_msgs/msg/TFMessage`

Topic: `/tf_static`. `perception` publishes `turret_base` → `turret_camera`
(zero until the camera mount is measured).

```
geometry_msgs/TransformStamped[] transforms
    std_msgs/Header header          # frame_id = parent ("turret_base")
    string child_frame_id           # "turret_camera"
    geometry_msgs/Transform transform
        geometry_msgs/Vector3 translation   # x, y, z in meters
        geometry_msgs/Quaternion rotation   # x, y, z, w
```
