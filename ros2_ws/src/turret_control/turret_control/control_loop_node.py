"""Control loop node: /turret/target -> /turret/command.

Thin ROS wrapper around aiming.py. On every target message it computes a relative
command. If no target arrives for `target_timeout` seconds, the target is "lost" and
it publishes STOP at `stop_rate` Hz, so the base stops and the Arduino's watchdog
stays fed.

    ros2 run turret_control control_loop_node
"""

import math

from rclpy.node import Node

from turret_common import topics
from turret_common.node_utils import Params, run_node
from turret_control.aiming import STOP, angle_error, compute_command
from turret_interfaces.msg import TargetLocation, TurretCommand

DEFAULTS = {
    'elevation_gain': 0.3,      # fraction of the pitch error corrected per command
    'base_gain': 1.0,           # base speed per radian of yaw error
    'max_base_speed': 0.5,      # -1..1 scale
    'aim_tolerance_deg': 1.0,   # smaller errors count as on target
    'target_timeout': 0.5,      # s without a target message -> target lost
    'stop_rate': 10.0,          # Hz, STOP commands while no target
}


class ControlLoopNode(Node):

    def __init__(self):
        super().__init__('control_loop')
        self.params = Params(self, DEFAULTS)
        self.target_found = False
        self.last_target_time = None

        self.command_pub = self.create_publisher(TurretCommand, topics.COMMAND, 10)
        self.create_subscription(TargetLocation, topics.TARGET, self.on_target, 10)
        self.create_timer(1.0 / self.params.values.stop_rate, self.on_timer)
        self.get_logger().info(f'{topics.TARGET} -> {topics.COMMAND}')

    def on_target(self, msg: TargetLocation):
        self.params.refresh()
        p = self.params.values
        self.last_target_time = self.get_clock().now()
        self._set_found(True)

        error = angle_error(msg.position.x, msg.position.y, msg.position.z)
        command = compute_command(error, p.elevation_gain, p.base_gain, p.max_base_speed,
                                  math.radians(p.aim_tolerance_deg))
        self._publish(command)

    def on_timer(self):
        if self.target_found:
            age = (self.get_clock().now() - self.last_target_time).nanoseconds * 1e-9
            if age <= self.params.values.target_timeout:
                return  # target still fresh; on_target is sending commands
            self._set_found(False)
        self._publish(STOP)

    def _set_found(self, found: bool):
        if found != self.target_found:
            self.get_logger().info('target found' if found else 'target lost')
        self.target_found = found

    def _publish(self, command):
        msg = TurretCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.delta_elevation_deg = float(command.delta_elevation_deg)
        msg.base_speed = float(command.base_speed)
        self.command_pub.publish(msg)


def main(args=None):
    run_node(ControlLoopNode, args)
