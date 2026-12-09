"""Serial bridge node: /turret/command -> Arduino over USB serial.

No processing: each TurretCommand is formatted as one line (protocol.py) and written
to the serial port. If the port can't be opened (Arduino unplugged), it retries every
`reconnect_period` seconds. With port:='' it only logs the lines (dry run).

Run the air pump by hand (service /turret/pump, 0 = stop):
    ros2 service call /turret/pump turret_interfaces/srv/Pump "{duration_ms: 10000}"

It also reads everything the Arduino sends back. This is required, not optional: the
Arduino echoes every command, and if nobody reads it the Linux input buffer fills in
~10 s, the USB link stalls, and writes time out.
Routine replies (IN/OK) are logged at debug level, everything else (control ready,
WATCHDOG, ERR) at info. See all of it with:
    --ros-args --log-level serial_bridge:=debug

Gun elevation: every 'OK pitch=<deg>' reply is published on /turret/elevation as
degrees above level (pitch - level_pitch_deg), for control_loop's projectile motion.
In a dry run there is no Arduino, so it adds up the deltas itself (starting at
dry_run_start_pitch_deg, clamped to 0-180 like the firmware) and publishes that.

    ros2 run turret_serial serial_bridge_node
    ros2 run turret_serial serial_bridge_node --ros-args -p "port:=''"   # dry run
"""

import serial
from rclpy.node import Node
from std_msgs.msg import Float32

from turret_common import topics
from turret_common.node_utils import Params, run_node
from turret_interfaces.msg import TurretCommand
from turret_interfaces.srv import Pump
from turret_serial.protocol import format_command, format_fire, format_pump, parse_pitch

DEFAULTS = {
    'port': '/dev/ttyACM0',     # '' = dry run, only log
    'baud': 115200,
    'reconnect_period': 1.0,    # s between attempts to open the port
    'read_period': 0.02,        # s between reads of the Arduino's replies
    'level_pitch_deg': 115.0,   # MEASURE: pitch servo angle when the gun is level (PITCH_START in control.ino)
    'dry_run_start_pitch_deg': 115.0,  # dry run only: simulated servo angle at start
}

PITCH_LIMITS = (0.0, 180.0)     # same clamp as PITCH_MIN / PITCH_MAX in control.ino

ROUTINE_PREFIXES = ('IN ', 'OK ')


class SerialBridgeNode(Node):

    def __init__(self):
        super().__init__('serial_bridge')
        self.params = Params(self, DEFAULTS)
        self.serial = None
        self.rx_buffer = b''
        self.dry_run_pitch = self.params.values.dry_run_start_pitch_deg

        self.elevation_pub = self.create_publisher(Float32, topics.ELEVATION, 10)
        self.create_subscription(TurretCommand, topics.COMMAND, self.on_command, 10)
        self.create_timer(self.params.values.reconnect_period, self.connect)
        self.create_timer(self.params.values.read_period, self.read_replies)
        self.create_service(Pump, topics.PUMP, self.on_pump)
        self.connect()

    def connect(self):
        p = self.params.values
        if self.serial is not None or not p.port:
            return
        try:
            self.serial = serial.Serial(p.port, p.baud, timeout=0, write_timeout=0.1)
            self.rx_buffer = b''
            self.get_logger().info(f'connected to {p.port} at {p.baud} baud')
        except (serial.SerialException, OSError) as e:
            self.get_logger().warn(f'cannot open {p.port}: {e}', throttle_duration_sec=10.0)

    def disconnect(self, reason):
        self.get_logger().error(f'serial error, reconnecting: {reason}')
        try:
            self.serial.close()
        except (serial.SerialException, OSError):
            pass
        self.serial = None

    def on_command(self, msg: TurretCommand):
        line = format_command(msg.delta_elevation_deg, msg.base_speed)
        if msg.fire_ms > 0:
            line += format_fire(msg.fire_ms)
        if not self.params.values.port:
            for part in line.decode().splitlines():
                self.get_logger().info(f'dry run: {part}')
            self.dry_run_pitch = min(max(self.dry_run_pitch + msg.delta_elevation_deg,
                                         PITCH_LIMITS[0]), PITCH_LIMITS[1])
            self.publish_elevation(self.dry_run_pitch)
            return
        if self.serial is None:
            return  # not connected; the timer keeps retrying
        try:
            self.serial.write(line)
        except serial.SerialTimeoutException:
            # Busy link: drop this command, the next one follows shortly.
            # Don't reconnect: reopening the port resets the Arduino (~2 s freeze).
            self.get_logger().warn('serial write timed out, command dropped',
                                   throttle_duration_sec=2.0)
        except (serial.SerialException, OSError) as e:
            self.disconnect(e)

    def on_pump(self, request, response):
        """Service /turret/pump: send P <ms> to the Arduino (0 = stop)."""
        ms = request.duration_ms
        what = f'pump on for {ms} ms' if ms > 0 else 'pump stop'
        line = format_pump(ms)
        response.success = False
        if not self.params.values.port:
            response.success = True
            response.message = f'dry run: {line.decode().strip()}'
        elif self.serial is None:
            response.message = 'not connected to the Arduino'
        else:
            try:
                self.serial.write(line)
                response.success = True
                response.message = what
            except (serial.SerialException, OSError) as e:
                self.disconnect(e)
                response.message = f'serial write failed: {e}'
        log = self.get_logger().info if response.success else self.get_logger().warn
        log(response.message)
        return response

    def read_replies(self):
        if self.serial is None:
            return
        try:
            data = self.serial.read(self.serial.in_waiting or 1)
        except (serial.SerialException, OSError) as e:
            self.disconnect(e)
            return
        if not data:
            return
        self.rx_buffer += data
        *lines, self.rx_buffer = self.rx_buffer.split(b'\n')
        for raw in lines:
            text = raw.decode('ascii', errors='replace').strip()
            if not text:
                continue
            pitch = parse_pitch(text)
            if pitch is not None:
                self.publish_elevation(pitch)
            if text.startswith(ROUTINE_PREFIXES):
                self.get_logger().debug(f'arduino: {text}')
            else:
                self.get_logger().info(f'arduino: {text}')
        if len(self.rx_buffer) > 256:  # no newline in a long time: junk, drop it
            self.rx_buffer = b''

    def publish_elevation(self, pitch_deg):
        self.params.refresh()
        msg = Float32()
        msg.data = float(pitch_deg - self.params.values.level_pitch_deg)
        self.elevation_pub.publish(msg)

    def shutdown(self):
        if self.serial is not None:
            self.serial.close()


def main(args=None):
    run_node(SerialBridgeNode, args)
