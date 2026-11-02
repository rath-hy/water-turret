"""Perception node: camera image -> TargetLocation on topics.TARGET.

Skeleton only. Detection logic (ArUco / HSV) will live in a separate,
ROS-free module (e.g. detector.py) that this node calls.
"""

import rclpy
from rclpy.node import Node

from turret_common import topics
from turret_interfaces.msg import TargetLocation


class PerceptionNode(Node):

    def __init__(self):
        super().__init__('perception')
        self.target_pub = self.create_publisher(TargetLocation, topics.TARGET, 10)
        # TODO(priority 4): subscribe to the camera image and publish detections.
        self.get_logger().info(f'publishing {topics.TARGET}')


def main(args=None):
    rclpy.init(args=args)
    node = PerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
