"""Hardware bridge: TurretCommand + Fire service -> Arduino over serial.

Thin ROS wrapper around actuators.py (calibrated angle/speed -> PWM) and
protocol.py (serial line format). With `port: ''` it runs in dry-run mode and
just logs what it would send, so the full stack runs without an Arduino.

Also publishes /joint_states for RViz. Elevation is the commanded angle; the
base azimuth is dead-reckoned from the commanded speed (a continuous servo has
no position feedback), so it's only approximate — the turret aims with the
camera, not with this estimate.
"""

import math
import time

from rclpy.node import Node
from sensor_msgs.msg import JointState

from turret_common import frames, topics
from turret_common.node_utils import Params, run_node
from turret_hardware import protocol
from turret_hardware.actuators import ContinuousServo, PositionServo, PumpCurve
from turret_interfaces.msg import TurretCommand
from turret_interfaces.srv import Fire

DEFAULTS = {
    'port': '',                 # e.g. /dev/ttyACM0; '' = dry run (no Arduino)
    'baud': 115200,
    'send_rate': 20.0,          # Hz; must beat the firmware's 500 ms watchdog
    'command_timeout': 0.5,     # s without a TurretCommand -> stop the base
    'max_fire_duration': 2.0,   # s, safety cap on a single burst
    'boot_delay': 2.0,          # s; the Uno resets when the port opens
    # Elevation servo (180°)
    'elevation_min_us': 500,
    'elevation_max_us': 2500,
    'elevation_range_deg': 180.0,
    'elevation_zero_deg': 90.0,
    'elevation_direction': 1,
    'elevation_limit_min_deg': 0.0,
    'elevation_limit_max_deg': 180.0,
    # Base servo (360° continuous)
    'base_stop_us': 1500,
    'base_span_us': 500,
    'base_deadband_us': 30,
    'base_direction': 1,
    'base_max_rate': 3.0,       # rad/s at full speed, only for the azimuth estimate
    # Pump: measured launch speed (m/s) for each duty (0-255)
    'pump_speeds': [3.0, 6.0],
    'pump_duties': [128, 255],
}


class HardwareNode(Node):

    def __init__(self):
        super().__init__('hardware')
        self.params = Params(self, DEFAULTS)
        self._load_calibration()

        self.command = TurretCommand()
        self.command_time = None
        self.fire_until = 0.0
        self.fire_duty = 0
        self.azimuth = 0.0
        self.last_tick = time.monotonic()

        self.serial = None
        self.next_connect = 0.0
        self.connect()

        self.joint_pub = self.create_publisher(JointState, topics.JOINT_STATES, 10)
        self.create_subscription(TurretCommand, topics.COMMAND, self.on_command, 10)
        self.create_service(Fire, topics.FIRE, self.on_fire)
        self.create_timer(1.0 / self.params.values.send_rate, self.tick)

    # -- configuration -----------------------------------------------------

    def _load_calibration(self):
        p = self.params.values
        self.elevation_servo = PositionServo(
            p.elevation_min_us, p.elevation_max_us, p.elevation_range_deg,
            p.elevation_zero_deg, p.elevation_direction,
            p.elevation_limit_min_deg, p.elevation_limit_max_deg)
        self.base_servo = ContinuousServo(
            p.base_stop_us, p.base_span_us, p.base_deadband_us, p.base_direction)
        self.pump = PumpCurve(tuple(p.pump_speeds), tuple(int(d) for d in p.pump_duties))

    # -- serial ------------------------------------------------------------

    def connect(self):
        port = self.params.values.port
        if not port:
            self.get_logger().info('no port set: DRY RUN, commands are only logged')
            return
        try:
            import serial  # pyserial; imported here so dry run doesn't need it
            self.serial = serial.Serial(port, self.params.values.baud, timeout=0)
            self.get_logger().info(f'opened {port}, waiting for the Arduino to boot')
            time.sleep(self.params.values.boot_delay)
        except Exception as e:  # noqa: BLE001 - any failure means "retry later"
            self.serial = None
            self.next_connect = time.monotonic() + 2.0
            self.get_logger().error(f'cannot open {port}: {e}; retrying')

    def send(self, data: bytes):
        if self.serial is None:
            if self.params.values.port and time.monotonic() >= self.next_connect:
                self.connect()
            if self.serial is None:
                self.get_logger().debug(f'[dry run] {data!r}')
                return
        try:
            self.serial.write(data)
            for line in self.serial.read(self.serial.in_waiting or 0).splitlines():
                if line.strip():
                    self.get_logger().info(f'arduino: {line.decode(errors="replace")}')
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'serial error: {e}; reconnecting')
            self.serial = None
            self.next_connect = time.monotonic() + 2.0

    # -- ROS callbacks -----------------------------------------------------

    def on_command(self, msg: TurretCommand):
        self.command = msg
        self.command_time = time.monotonic()

    def on_fire(self, request: Fire.Request, response: Fire.Response):
        now = time.monotonic()
        if now < self.fire_until:
            response.success = False
            response.message = 'already firing'
            return response
        duration = min(max(request.duration, 0.0), self.params.values.max_fire_duration)
        self.fire_duty = self.pump.speed_to_duty(request.launch_speed)
        self.fire_until = now + duration
        response.success = True
        response.message = (f'firing {duration:.2f} s at duty {self.fire_duty} '
                            f'({request.launch_speed:.2f} m/s)')
        self.get_logger().info(response.message)
        return response

    def tick(self):
        if self.params.refresh():
            self._load_calibration()
        now = time.monotonic()
        dt, self.last_tick = now - self.last_tick, now

        fresh = (self.command_time is not None
                 and now - self.command_time < self.params.values.command_timeout)
        base_speed = self.command.base_speed if fresh else 0.0
        elevation = self.command.elevation
        duty = self.fire_duty if now < self.fire_until else 0

        self.send(protocol.Command(
            self.base_servo.speed_to_us(base_speed),
            self.elevation_servo.angle_to_us(elevation),
            duty).encode())

        self.azimuth += base_speed * self.params.values.base_max_rate * dt
        self.azimuth = math.atan2(math.sin(self.azimuth), math.cos(self.azimuth))
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = [frames.AZIMUTH_JOINT, frames.ELEVATION_JOINT]
        js.position = [self.azimuth, elevation]
        self.joint_pub.publish(js)

    def shutdown(self):
        """Stop the motors and pump before exiting."""
        if self.serial is not None:
            try:
                self.serial.write(protocol.STOP)
                self.serial.flush()
                self.serial.close()
            except Exception:  # noqa: BLE001
                pass


def main(args=None):
    run_node(HardwareNode, args)
