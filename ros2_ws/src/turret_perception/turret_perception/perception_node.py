"""Perception node: camera image -> TargetLocation on topics.TARGET.

Thin ROS wrapper: converts images with cv_bridge, runs a detector from
detectors.py, transforms the best detection into turret_base with
transforms.CameraMount, and publishes. Works with the RealSense (color +
aligned depth) or any camera that publishes Image + CameraInfo
(e.g. image_source_node with a laptop webcam).
"""

import math

import numpy as np
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import StaticTransformBroadcaster

from turret_common import frames, topics
from turret_common.node_utils import Params, run_node
from turret_interfaces.msg import TargetLocation
from turret_perception.detectors import best_detection, draw_detections, make_detector
from turret_perception.transforms import CameraMount, matrix_to_quaternion

DEFAULTS = {
    'mode': 'aruco',                # 'aruco' or 'color'
    # Topics (defaults match realsense2_camera 4.x)
    'image_topic': '/camera/camera/color/image_raw',
    'camera_info_topic': '/camera/camera/color/camera_info',
    'depth_topic': '/camera/camera/aligned_depth_to_color/image_raw',  # '' = no depth
    'depth_scale': 0.001,           # 16-bit depth units -> m (RealSense: mm)
    'max_depth_age': 0.2,           # s; older depth frames are ignored
    # ArUco
    'aruco_dictionary': 'DICT_5X5_50',  # the class tags (aruco_svg_files)
    'marker_size': 0.150,           # m, black square edge
    'target_id': -1,                # -1 = any marker
    # Color (OpenCV HSV: H 0-179, S/V 0-255; lower H > upper H wraps around)
    'hsv_lower': [0, 120, 70],
    'hsv_upper': [10, 255, 255],
    'min_area': 200.0,              # px
    'object_width': 0.10,           # m, used for distance when there's no depth
    'min_confidence': 0.3,
    # Camera pose in turret_base (from calibrate_extrinsic)
    'camera_xyz': [0.05, 0.0, 0.15],
    'camera_rpy_deg': [0.0, 0.0, 0.0],
    'publish_debug_image': True,
}


class PerceptionNode(Node):

    def __init__(self):
        super().__init__('perception')
        self.params = Params(self, DEFAULTS)
        self.bridge = CvBridge()
        self.K = None
        self.D = None
        self.depth = None
        self.depth_time = None
        self.tf_broadcaster = StaticTransformBroadcaster(self)
        self._configure()

        p = self.params.values
        self.target_pub = self.create_publisher(TargetLocation, topics.TARGET, 10)
        self.debug_pub = self.create_publisher(Image, topics.DEBUG_IMAGE, 1)
        self.create_subscription(CameraInfo, p.camera_info_topic, self.on_camera_info,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, p.image_topic, self.on_image, qos_profile_sensor_data)
        if p.depth_topic:
            self.create_subscription(Image, p.depth_topic, self.on_depth,
                                     qos_profile_sensor_data)
        self.get_logger().info(f'{p.mode} detector on {p.image_topic} -> {topics.TARGET}')

    def _configure(self):
        """(Re)build the detector and camera mount from the current parameters."""
        p = self.params.values
        self.detector = make_detector(
            p.mode, dictionary=p.aruco_dictionary, marker_size=p.marker_size,
            target_id=p.target_id, hsv_lower=p.hsv_lower, hsv_upper=p.hsv_upper,
            min_area=p.min_area, object_width=p.object_width)
        self.mount = CameraMount(p.camera_xyz, [math.radians(a) for a in p.camera_rpy_deg])
        self._broadcast_camera_tf()

    def _broadcast_camera_tf(self):
        """turret_base -> turret_camera, so RViz shows where we think the camera is."""
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = frames.TURRET_BASE
        t.child_frame_id = frames.TURRET_CAMERA
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = \
            (float(v) for v in self.mount.translation)
        q = matrix_to_quaternion(self.mount.rotation)
        t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, \
            t.transform.rotation.w = q
        self.tf_broadcaster.sendTransform(t)

    # -- callbacks -----------------------------------------------------------

    def on_camera_info(self, msg: CameraInfo):
        self.K = np.array(msg.k, dtype=float).reshape(3, 3)
        self.D = np.array(msg.d, dtype=float)

    def on_depth(self, msg: Image):
        depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        if depth.dtype == np.uint16:
            depth = depth.astype(np.float32) * self.params.values.depth_scale
        self.depth = depth
        self.depth_time = self.get_clock().now()

    def on_image(self, msg: Image):
        if self.params.refresh():
            self._configure()
        if self.K is None:
            self.get_logger().warn('waiting for camera_info', throttle_duration_sec=5.0)
            return
        p = self.params.values
        image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        depth = None
        if self.depth is not None:
            age = (self.get_clock().now() - self.depth_time).nanoseconds * 1e-9
            if age <= p.max_depth_age:
                depth = self.depth

        detections = self.detector.detect(image, self.K, self.D, depth=depth)
        detections = [d for d in detections if d.confidence >= p.min_confidence]
        chosen = best_detection(detections)

        if chosen is not None:
            self.target_pub.publish(self._to_message(chosen, msg.header.stamp))
        if p.publish_debug_image and self.debug_pub.get_subscription_count() > 0:
            debug = self.bridge.cv2_to_imgmsg(draw_detections(image, detections, chosen), 'bgr8')
            debug.header = msg.header
            self.debug_pub.publish(debug)

    def _to_message(self, detection, stamp) -> TargetLocation:
        out = TargetLocation()
        out.header.stamp = stamp
        out.header.frame_id = frames.TURRET_BASE
        if detection.marker_id >= 0:
            out.source = TargetLocation.SOURCE_ARUCO
        else:
            out.source = TargetLocation.SOURCE_COLOR
        out.marker_id = detection.marker_id
        x, y, z = self.mount.optical_to_turret(detection.position)
        out.position.x, out.position.y, out.position.z = float(x), float(y), float(z)
        out.width = float(detection.width)
        out.height = float(detection.height)
        out.confidence = float(detection.confidence)
        return out


def main(args=None):
    run_node(PerceptionNode, args)
