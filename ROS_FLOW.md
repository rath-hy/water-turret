# ROS Flow

All current nodes and topics. Rectangles are nodes, hexagons are topics.
Message definitions: [MESSAGES.md](MESSAGES.md).

```mermaid
flowchart LR
    %% Hardware and external
    RS[(RealSense camera)]
    BROWSER([Browser])

    %% Nodes
    camera[camera<br/><i>realsense2_camera</i>]
    perception[perception<br/><i>turret_perception</i>]
    web_view[web_view<br/><i>turret_perception</i>]

    %% Topics
    T_color{{/camera/camera/color/image_raw<br/>sensor_msgs/Image}}
    T_info{{/camera/camera/color/camera_info<br/>sensor_msgs/CameraInfo}}
    T_depth{{/camera/camera/aligned_depth_to_color/image_raw<br/>sensor_msgs/Image}}
    T_target{{/turret/target<br/>turret_interfaces/TargetLocation}}
    T_debug{{/turret/debug_image<br/>sensor_msgs/Image}}
    T_tf{{/tf_static<br/>tf2_msgs/TFMessage}}

    %% Data flow
    RS -- USB --> camera
    camera --> T_color --> perception
    camera --> T_info --> perception
    camera --> T_depth --> perception
    perception --> T_target --> web_view
    perception --> T_debug --> web_view
    perception --> T_tf
    web_view -- "HTTP :8080" --> BROWSER
```

- **Services:** none.
- `/tf_static` has no subscriber yet (for RViz or a future planning node).
