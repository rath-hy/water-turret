"""Control loop node: /turret/target -> /turret/command.

Thin ROS wrapper around aiming.py. On every target message it computes a relative
command with one PID per axis (dt from the message stamps). Gains are ROS
parameters and apply live, e.g.

    ros2 param set /control_loop base_kd 0.5

If no target arrives for `target_timeout` seconds, the target is "lost" and
it publishes STOP at `stop_rate` Hz, so the base stops and the Arduino's watchdog
stays fed, and the PIDs are reset.

Shooting: when fire_enabled is true and FireGate says the gun has been on target
long enough, the command carries fire_ms and the Arduino opens the valve.
    ros2 param set /control_loop fire_enabled true

Projectile motion: when ballistics_enabled is true, the gun aims above the target so
the water's drop lands it on the target (aiming.ballistic_error). It needs the gun's
tilt from /turret/elevation (published by serial_bridge) and the measured launch_speed.
Without a fresh elevation, or if the target is out of range at launch_speed, it
aims straight at the target and does not fire. Calibrate launch_speed live:
    ros2 param set /control_loop launch_speed 6.5

    ros2 run turret_control control_loop_node
"""

import math

from rclpy.node import Node
from std_msgs.msg import Float32

from turret_common import topics
from turret_common.node_utils import Params, run_node
from turret_control.aiming import (PID, STOP, FireGate, angle_error, ballistic_error,
                                   compute_command)
from turret_interfaces.msg import TargetLocation, TurretCommand

# defaults, change turret.yaml!!!
DEFAULTS = {
    # Elevation PID: pitch error (deg) -> delta elevation (deg) per command
    'elevation_kp': 0.6,
    'elevation_ki': 0.0,
    'elevation_kd': 0.0,
    # Base PID: yaw error (rad) -> base speed (-1..1)
    'base_kp': 2.5,
    'base_ki': 0.0,
    'base_kd': 1.0,
    'max_base_speed': 1.0,      # -1..1 scale
    'aim_tolerance_deg': 1.0,   # smaller errors count as on target
    'target_timeout': 0.5,      # s without a target message -> target lost
    'stop_rate': 10.0,          # Hz, STOP commands while no target
    # Shooting
    'fire_enabled': False,      # master switch: never shoots while false
    'fire_tolerance_deg': 2.0,  # yaw and pitch error must both be under this
    'fire_hold_time': 0.1,      # s on target before shooting
    'fire_duration_ms': 50,     # valve open time per shot
    'fire_cooldown': 10.0,      # s between shots
    # Projectile motion
    'ballistics_enabled': True,   # False = aim straight at the target
    'launch_speed': 9.5,        # m/s, measured by test shots (RUNBOOK.md)
    'gravity': 9.81,            # m/s^2
    'elevation_timeout': 0.5,   # s: older /turret/elevation readings count as missing
    'nozzle_offset': [0.0, 0.0, 0.0],  # m, nozzle tip relative to the camera: forward, left, up
}


class ControlLoopNode(Node):

    def __init__(self):
        super().__init__('control_loop')
        self.params = Params(self, DEFAULTS)
        self.target_found = False
        self.last_target_time = None
        self.last_stamp = None  # stamp of the previous target message, for dt
        self.elevation_pid = PID(kp=0.0)
        self.base_pid = PID(kp=0.0)
        self.fire_gate = FireGate()
        self.elevation_deg = None   # gun tilt above level, from serial_bridge
        self.elevation_time = None
        self._apply_gains()

        self.command_pub = self.create_publisher(TurretCommand, topics.COMMAND, 10)
        self.create_subscription(TargetLocation, topics.TARGET, self.on_target, 10)
        self.create_subscription(Float32, topics.ELEVATION, self.on_elevation, 10)
        self.create_timer(1.0 / self.params.values.stop_rate, self.on_timer)
        self.get_logger().info(f'{topics.TARGET} -> {topics.COMMAND}')

    def _apply_gains(self):
        """Copy the current parameters into the PIDs (keeps their state)."""
        p = self.params.values
        self.elevation_pid.kp = p.elevation_kp
        self.elevation_pid.ki = p.elevation_ki
        self.elevation_pid.kd = p.elevation_kd
        self.base_pid.kp = p.base_kp
        self.base_pid.ki = p.base_ki
        self.base_pid.kd = p.base_kd
        self.base_pid.output_limit = p.max_base_speed

    def on_target(self, msg: TargetLocation):
        if self.params.refresh():
            self._apply_gains()
        p = self.params.values
        self.last_target_time = self.get_clock().now()
        self._set_found(True)

        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        dt = 0.0 if self.last_stamp is None else stamp - self.last_stamp
        self.last_stamp = stamp

        error = angle_error(msg.position.x, msg.position.y, msg.position.z)
        can_fire = True
        if p.ballistics_enabled:
            error, can_fire = self._ballistic_error(msg, error)
        command = compute_command(error, self.elevation_pid, self.base_pid, dt,
                                  math.radians(p.aim_tolerance_deg))

        fire_ms = 0
        if p.fire_enabled and can_fire and self.fire_gate.update(
                error, stamp, math.radians(p.fire_tolerance_deg),
                p.fire_hold_time, p.fire_cooldown):
            fire_ms = p.fire_duration_ms
            extra = f' at launch_speed {p.launch_speed} m/s' if p.ballistics_enabled else ''
            self.get_logger().info(f'FIRE {fire_ms} ms{extra}')
        self._publish(command, fire_ms)

    def on_elevation(self, msg: Float32):
        self.elevation_deg = msg.data
        self.elevation_time = self.get_clock().now()

    def _ballistic_error(self, msg, line_of_sight):
        """(error, can_fire): aim above the target so the water lands on it.

        Falls back to the line of sight, and blocks firing, when the gun's tilt is
        unknown or the target is out of range at launch_speed.
        """
        p = self.params.values
        log = self.get_logger()
        if self.elevation_time is None or \
                (self.get_clock().now() - self.elevation_time).nanoseconds * 1e-9 > p.elevation_timeout:
            log.warn(f'no fresh {topics.ELEVATION} (is serial_bridge running?): '
                     'aiming straight at the target, not firing', throttle_duration_sec=2.0)
            return line_of_sight, False
        shot = ballistic_error(msg.position.x, msg.position.y, msg.position.z,
                               math.radians(self.elevation_deg), p.launch_speed, p.gravity,
                               tuple(p.nozzle_offset))
        if shot is None:
            log.warn(f'target out of range at launch_speed {p.launch_speed} m/s: '
                     'aiming straight at it, not firing', throttle_duration_sec=2.0)
            return line_of_sight, False
        log.info(f'shot: distance {shot.distance:.2f} m, height {shot.height:+.2f} m, '
                 f'gun {self.elevation_deg:+.1f} deg, launch {math.degrees(shot.launch_angle):+.1f} deg, '
                 f'lead {math.degrees(shot.lead):+.1f} deg, v {p.launch_speed} m/s',
                 throttle_duration_sec=1.0)
        return shot.error, True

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
            if not found:
                # Fresh start next time: no stale integral / derivative / dt.
                self.elevation_pid.reset()
                self.base_pid.reset()
                self.fire_gate.reset()
                self.last_stamp = None
        self.target_found = found

    def _publish(self, command, fire_ms=0):
        msg = TurretCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.delta_elevation_deg = float(command.delta_elevation_deg)
        msg.base_speed = float(command.base_speed)
        msg.fire_ms = int(fire_ms)
        self.command_pub.publish(msg)


def main(args=None):
    run_node(ControlLoopNode, args)
