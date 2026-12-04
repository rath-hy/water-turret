# ROS Flow

All nodes and topics. Message definitions: [MESSAGES.md](MESSAGES.md).

| Shape | Meaning |
|---|---|
| Rectangle | Node |
| Box around shapes | A node and its functions |
| Labeled box | Group (Control, Debug view), layout only |
| Circle, `name()` | Function inside a node (not a node) |
| Hexagon | Topic |
| Cylinder | Hardware |
| Dashed | Planned, not implemented yet |

```mermaid
flowchart TB
    %% Camera pipeline
    RS[(RealSense camera)]
    camera[camera<br/><i>realsense2_camera</i>]
    T_color{{/camera/camera/color/image_raw<br/>sensor_msgs/Image}}
    T_info{{/camera/camera/color/camera_info<br/>sensor_msgs/CameraInfo}}
    T_depth{{/camera/camera/aligned_depth_to_color/image_raw<br/>sensor_msgs/Image}}
    perception[perception<br/><i>turret_perception</i>]
    T_target{{/turret/target<br/>turret_interfaces/TargetLocation}}
    T_tf{{/tf_static<br/>tf2_msgs/TFMessage}}

    RS -- USB --> camera
    camera --> T_color --> perception
    camera --> T_info --> perception
    camera --> T_depth --> perception
    perception --> T_target
    perception --> T_tf

    %% Control branch (left)
    subgraph CONTROL[Control]
        subgraph CL_box[" "]
            control_loop[control_loop<br/><i>planned</i>]
            angle_error(("angle error<br/>estimation()"))
        end
        T_cmd{{/turret/command<br/><i>type TBD</i>}}
        serial_bridge[serial_bridge<br/><i>planned</i>]
        ARDUINO[(Arduino Uno)]
    end

    T_target --> control_loop
    T_tf --> control_loop
    control_loop -- "target position" --> angle_error
    angle_error -- "angle error" --> control_loop
    control_loop --> T_cmd --> serial_bridge
    serial_bridge -- "serial (USB)" --> ARDUINO

    %% Debug view branch (right)
    subgraph DEBUG[Debug view]
        T_debug{{/turret/debug_image<br/>sensor_msgs/Image}}
        web_view[web_view<br/><i>turret_perception</i>]
        BROWSER([Browser])
    end

    perception --> T_debug --> web_view
    T_target --> web_view
    web_view -- "HTTP :8080" --> BROWSER

    %% Planned
    classDef planned stroke-dasharray: 5 5
    class control_loop,angle_error,serial_bridge,T_cmd,ARDUINO planned
    style CL_box stroke-dasharray: 5 5
```

- **Services:** none.
- **`control_loop`** (planned): subscribes to `/turret/target`. Perception only publishes
  while a target is seen, so "target found" = a message arrived within a timeout.
  - **angle error estimation**: from the target position and the TF tree
    (`turret_base` → `turret_camera`), how far the turret is from pointing at the target.
- **`serial_bridge`** (planned): forwards `/turret/command` to the Arduino over serial.
  No processing: it only formats and sends.
- **`/turret/command`**: message type not defined yet.
