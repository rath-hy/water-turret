# Messages

Every message type on the topics in [ROS_FLOW.md](ROS_FLOW.md).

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
