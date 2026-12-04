# turret_bringup

Starts the turret's nodes with the right settings. Has no nodes of its own.

| File | Does |
|---|---|
| `launch/camera_test.launch.py` | Starts the 3 nodes below |
| `config/turret.yaml` | Parameter values for the nodes |
| `turret_bringup/camera.py` | Starts the RealSense driver with our settings |
| `turret_bringup/config.py` | Merges launch arguments into `turret.yaml` |
| `setup.py` | Installs the launch and config files on `colcon build` |

## Package: in and out

```mermaid
flowchart LR
    USB[RealSense over USB] --> PKG
    ARGS[launch args] --> PKG
    YAML[turret.yaml] --> PKG
    PKG[turret_bringup<br/>camera_test.launch.py]
    PKG -- /turret/target --> OUT1[consumers, e.g. planning]
    PKG -- "HTTP :8080" --> OUT2[browser]
```

## Nodes: in and out

| Node | Package | Responsibility |
|---|---|---|
| `camera` | `realsense2_camera` | Publish color image, depth image, camera calibration |
| `perception` | `turret_perception` | Find the tag, publish its 3D position and an annotated image |
| `web_view` | `turret_perception` | Show the annotated image and position in a browser |

```mermaid
flowchart LR
    USB[RealSense over USB] --> camera

    subgraph turret_bringup
        camera
        perception
        web_view
    end

    camera -- color image --> perception
    camera -- camera calibration --> perception
    camera -- depth image --> perception
    perception -- /turret/debug_image --> web_view
    perception -- /turret/target --> web_view

    perception -- /turret/target --> OUT1[consumers, e.g. planning]
    web_view -- "HTTP :8080" --> OUT2[browser]
```

| Node | In | Out |
|---|---|---|
| `camera` | RealSense (USB) | `/camera/camera/color/image_raw`, `/camera/camera/color/camera_info`, `/camera/camera/aligned_depth_to_color/image_raw` |
| `perception` | the 3 camera topics | `/turret/target`, `/turret/debug_image` |
| `web_view` | `/turret/debug_image`, `/turret/target` | web page on port 8080 |

## Interface for new nodes

### Topics you can subscribe to

| Topic | Type | QoS | When |
|---|---|---|---|
| `/turret/target` | `turret_interfaces/msg/TargetLocation` | reliable, depth 10 | Once per camera frame (~15 Hz) **only while a target is seen**. No message = no target. |
| `/turret/debug_image` | `sensor_msgs/msg/Image`, encoding `bgr8` | sensor data (best effort) | Every camera frame, **only while someone subscribes** |
| `/camera/camera/color/image_raw` | `sensor_msgs/msg/Image`, encoding `rgb8` | sensor data | 15 Hz, 640×480 |
| `/camera/camera/aligned_depth_to_color/image_raw` | `sensor_msgs/msg/Image`, encoding `16UC1` (millimeters, 0 = no reading) | sensor data | 15 Hz, 640×480, pixel-aligned with color |
| `/camera/camera/color/camera_info` | `sensor_msgs/msg/CameraInfo` | sensor data | 15 Hz |

### TF

`perception` publishes a static transform `turret_base` → `turret_camera`. The camera's real
position on the turret **has not been measured yet**, so `camera_test.launch.py` sets it to zero:
`turret_base` and `turret_camera` are the same point (the camera lens).

### `TargetLocation` message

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

`turret_base` rotates with the turret, so `atan2(y, x)` is how far the turret still needs to turn.
Until the camera mount is measured, `position` is measured from the camera lens.

### Minimal subscriber

Add `<exec_depend>turret_interfaces</exec_depend>` to your `package.xml`, then:

```python
import rclpy
from rclpy.node import Node
from turret_interfaces.msg import TargetLocation


class MyNode(Node):
    def __init__(self):
        super().__init__('my_node')
        self.create_subscription(TargetLocation, '/turret/target', self.on_target, 10)

    def on_target(self, msg):
        p = msg.position
        self.get_logger().info(f'tag {msg.marker_id} at x={p.x:.2f} y={p.y:.2f} z={p.z:.2f}')


rclpy.init()
rclpy.spin(MyNode())
```

## Run

```bash
ros2 launch turret_bringup camera_test.launch.py
```

Positions are measured from the camera: x forward, y left, z up.
