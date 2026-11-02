"""Planning node: TargetLocation -> AimCommand.

Skeleton only. The projectile-motion solver will live in a separate,
ROS-free module (e.g. ballistics.py) so it can be unit-tested with plain pytest.
"""

import rclpy
from rclpy.node import Node

from turret_common import topics
from turret_interfaces.msg import AimCommand, TargetLocation


class PlanningNode(Node):

    def __init__(self):
        super().__init__('planning')
        self.aim_pub = self.create_publisher(AimCommand, topics.AIM, 10)
        self.create_subscription(TargetLocation, topics.TARGET, self.on_target, 10)
        self.get_logger().info(f'{topics.TARGET} -> {topics.AIM}')

    def on_target(self, msg: TargetLocation):
        # TODO(priority 2): solve azimuth / elevation / launch speed and publish.
        p = msg.position
        self.get_logger().debug(f'target at ({p.x:.2f}, {p.y:.2f}, {p.z:.2f})')


def main(args=None):
    rclpy.init(args=args)
    node = PlanningNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
