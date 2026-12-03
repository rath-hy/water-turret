"""Web view node: shows the camera + detections in a browser (the Pi has no screen).

    ros2 run turret_perception web_view_node
    then open http://turret.local:8080 on a laptop or phone on the same Wi-Fi.

Subscribes to the perception debug image (or any Image topic), the target, and
the patrol state, and hands them to web_view.WebView. Thin wrapper only.
"""

import time

from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from turret_common import topics
from turret_common.node_utils import Params, run_node
from turret_interfaces.msg import TargetLocation
from turret_perception.web_view import WebView, encode_jpeg

DEFAULTS = {
    'port': 8080,
    # The perception debug image (detections drawn on). Use
    # /camera/camera/color/image_raw to see the raw camera without perception.
    'image_topic': topics.DEBUG_IMAGE,
    'max_rate': 10.0,       # Hz; JPEG encoding costs CPU on the Pi
    'jpeg_quality': 70,
}


class WebViewNode(Node):

    def __init__(self):
        super().__init__('web_view')
        self.params = Params(self, DEFAULTS)
        p = self.params.values
        self.bridge = CvBridge()
        self._last_frame = 0.0
        self.view = WebView(port=p.port).start()

        self.create_subscription(Image, p.image_topic, self.on_image, qos_profile_sensor_data)
        self.create_subscription(TargetLocation, topics.TARGET, self.on_target, 10)
        self.create_subscription(String, topics.PATROL_STATE, self.on_patrol_state, 10)
        self.get_logger().info(
            f'web view on port {self.view.port} showing {p.image_topic}: '
            f'open http://<pi-hostname>.local:{self.view.port}')

    def on_image(self, msg: Image):
        p = self.params.values
        now = time.monotonic()
        if p.max_rate > 0 and now - self._last_frame < 1.0 / p.max_rate:
            return
        self._last_frame = now
        image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        self.view.set_frame(encode_jpeg(image, p.jpeg_quality))

    def on_target(self, msg: TargetLocation):
        self.view.set_status('target', {
            'x': msg.position.x, 'y': msg.position.y, 'z': msg.position.z,
            'marker_id': msg.marker_id, 'confidence': msg.confidence,
            'frame': msg.header.frame_id})

    def on_patrol_state(self, msg: String):
        self.view.set_status('patrol_state', msg.data)

    def shutdown(self):
        self.view.stop()


def main(args=None):
    run_node(WebViewNode, args)
