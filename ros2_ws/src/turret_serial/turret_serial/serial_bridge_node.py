"""Serial bridge node: /turret/command -> Arduino over USB serial.

No processing: each TurretCommand is formatted as one line (protocol.py) and written
to the serial port. If the port can't be opened (Arduino unplugged), it retries every
`reconnect_period` seconds. With port:='' it only logs the lines (dry run).

    ros2 run turret_serial serial_bridge_node
    ros2 run turret_serial serial_bridge_node --ros-args -p "port:=''"   # dry run
"""

import serial
from rclpy.node import Node

from turret_common import topics
from turret_common.node_utils import Params, run_node
from turret_interfaces.msg import TurretCommand
from turret_serial.protocol import format_command

DEFAULTS = {
    'port': '/dev/ttyACM0',     # '' = dry run, only log
    'baud': 115200,
    'reconnect_period': 1.0,    # s between attempts to open the port
}


class SerialBridgeNode(Node):

    def __init__(self):
        super().__init__('serial_bridge')
        self.params = Params(self, DEFAULTS)
        self.serial = None

        self.create_subscription(TurretCommand, topics.COMMAND, self.on_command, 10)
        self.create_timer(self.params.values.reconnect_period, self.connect)
        self.connect()

    def connect(self):
        p = self.params.values
        if self.serial is not None or not p.port:
            return
        try:
            self.serial = serial.Serial(p.port, p.baud, timeout=0, write_timeout=0.1)
            self.get_logger().info(f'connected to {p.port} at {p.baud} baud')
        except serial.SerialException as e:
            self.get_logger().warn(f'cannot open {p.port}: {e}', throttle_duration_sec=10.0)

    def on_command(self, msg: TurretCommand):
        line = format_command(msg.delta_elevation_deg, msg.base_speed)
        if not self.params.values.port:
            self.get_logger().info(f'dry run: {line.decode().strip()}')
            return
        if self.serial is None:
            return  # not connected; the timer keeps retrying
        try:
            self.serial.write(line)
        except serial.SerialException as e:
            self.get_logger().error(f'serial write failed, reconnecting: {e}')
            self.serial.close()
            self.serial = None

    def shutdown(self):
        if self.serial is not None:
            self.serial.close()


def main(args=None):
    run_node(SerialBridgeNode, args)
