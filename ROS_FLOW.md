# ROS Flow

All nodes and topics. Message definitions: [MESSAGES.md](MESSAGES.md).

| Shape | Meaning |
|---|---|
| Rectangle | Node |
| Box around shapes | A node and its functions |
| Labeled box | Group (Control, Debug view), layout only |
| Circle, `name()` | Function inside a node (not a node) |
| Hexagon | Topic |
| Arrow label | Message type ([MESSAGES.md](MESSAGES.md)) |
| Cylinder | Hardware |
| Dashed | Planned, not implemented yet |

```mermaid
flowchart TB
    %% Camera pipeline
    RS[(RealSense camera)]
    camera[camera<br/><i>realsense2_camera</i>]
    T_color{{/camera/camera/color/image_raw}}
    T_info{{/camera/camera/color/camera_info}}
    T_depth{{/camera/camera/aligned_depth_to_color/image_raw}}
    perception[perception<br/><i>turret_perception</i>]
    T_target{{/turret/target}}
    T_tf{{/tf_static}}

    RS -- "USB (RealSense SDK)" --> camera
    camera -- "sensor_msgs/Image" --> T_color -- "sensor_msgs/Image" --> perception
    camera -- "sensor_msgs/CameraInfo" --> T_info -- "sensor_msgs/CameraInfo" --> perception
    camera -- "sensor_msgs/Image" --> T_depth -- "sensor_msgs/Image" --> perception
    perception -- "TargetLocation" --> T_target
    perception -- "tf2_msgs/TFMessage" --> T_tf

    %% Control branch (left)
    subgraph CONTROL[Control]
        subgraph CL_box[" "]
            control_loop[control_loop<br/><i>turret_control</i>]
            angle_error(("angle error<br/>estimation()"))
        end
        T_cmd{{/turret/command}}
        serial_bridge[serial_bridge<br/><i>turret_serial</i>]
        ARDUINO[(Arduino Uno)]
    end

    T_target -- "TargetLocation" --> control_loop
    control_loop -- "geometry_msgs/Point" --> angle_error
    angle_error -- "AngleError" --> control_loop
    control_loop -- "TurretCommand" --> T_cmd -- "TurretCommand" --> serial_bridge
    serial_bridge -- "serial line: C ..." --> ARDUINO
    ARDUINO -- "serial line: OK pitch=..." --> serial_bridge
    T_elev{{/turret/elevation}}
    serial_bridge -- "std_msgs/Float32" --> T_elev -- "std_msgs/Float32" --> control_loop

    %% Debug view branch (right)
    subgraph DEBUG[Debug view]
        T_debug{{/turret/debug_image}}
        web_view[web_view<br/><i>turret_perception</i>]
        BROWSER([Browser])
    end

    perception -- "sensor_msgs/Image" --> T_debug -- "sensor_msgs/Image" --> web_view
    T_target -- "TargetLocation" --> web_view
    web_view -- "HTTP :8080 (MJPEG + JSON)" --> BROWSER

    %% Planned
    classDef planned stroke-dasharray: 5 5
    class ARDUINO planned
```

## Notes

- **Services:** none.
- **Aiming is relative (visual servoing), no TF.** The camera is fixed to the gun tip, so
  the target's position in the camera frame *is* the aiming error. Each cycle,
  `control_loop` sends a correction; the next camera frame shows the new error.
- **`control_loop`** (`turret_control`): subscribes to `/turret/target`. Perception only publishes
  while a target is seen, so "target found" = a message arrived within a timeout.
  - **angle error estimation()**: from the target position in the camera frame,
    horizontal error = `atan2(y, x)`, vertical error = `atan2(z, hypot(x, y))`.
  - **patrol (scan.py)**: while no target is seen, it scans instead of stopping: the base
    turns one pass at a time (reversing each pass) and the gun steps through a list of
    elevations, until a tag shows up.
- **`/turret/command`**: `TurretCommand`, a *relative* command: Δ elevation angle + base speed.
  Send only a fraction of the error per cycle (gain < 1) so the gun doesn't overshoot
  while the servo is still moving.
- **`serial_bridge`** (`turret_serial`): forwards `/turret/command` to the Arduino over serial,
  and publishes the gun's tilt from the Arduino's replies on `/turret/elevation`.
  No processing: it only formats and sends.
- **Arduino** (planned, firmware not written yet): keeps the absolute elevation angle, adds each Δ, clamps to 0–180°.
- **`/tf_static`**: still published by perception, but nothing uses it now.
- **Later:** projectile motion (aiming above the target) will need the gun's absolute
  elevation. The Arduino already tracks it and can report it back.
