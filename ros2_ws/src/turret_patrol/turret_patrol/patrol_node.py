"""Patrol node: scan -> detect -> aim -> fire -> resume.

Skeleton only. The state machine itself will live in a separate, ROS-free
module (e.g. state_machine.py); this node just feeds it messages and timers.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from turret_common import topics
from turret_interfaces.msg import TargetLocation


class PatrolNode(Node):

    def __init__(self):
        super().__init__('patrol')
        self.state_pub = self.create_publisher(String, topics.PATROL_STATE, 10)
        self.create_subscription(TargetLocation, topics.TARGET, self.on_target, 10)
        self.get_logger().info(f'listening on {topics.TARGET}')

    def on_target(self, msg: TargetLocation):
        # TODO(priority 5): drive the state machine.
        pass


def main(args=None):
    rclpy.init(args=args)
    node = PatrolNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
