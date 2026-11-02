"""Patrol node: AimCommand -> TurretCommand + Fire service calls.

Thin ROS wrapper around state_machine.PatrolStateMachine: aims go in, a timer
steps the machine at `control_rate`, and its output becomes a TurretCommand
(and, once per engagement, a Fire request).
"""

import math

from rclpy.node import Node
from std_msgs.msg import String

from turret_common import topics
from turret_common.node_utils import Params, run_node
from turret_interfaces.msg import AimCommand, TurretCommand
from turret_interfaces.srv import Fire
from turret_patrol.state_machine import Aim, PatrolConfig, PatrolStateMachine

DEFAULTS = {
    'control_rate': 20.0,         # Hz
    'scan_speed': 0.3,            # normalized base speed
    'sweep_period': 0.0,          # s between scan direction flips; 0 = keep spinning
    'scan_elevation_deg': 10.0,
    'kp': 1.0,                    # base speed per rad of azimuth error
    'max_track_speed': 0.5,
    'aim_tolerance_deg': 2.0,
    'settle_time': 0.5,           # s
    'target_timeout': 1.0,        # s
    'fire_duration': 0.5,         # s
    'cooldown': 2.0,              # s
    'armed': False,               # safety: must be set true to actually fire
}


def config_from_params(p) -> PatrolConfig:
    return PatrolConfig(
        scan_speed=p.scan_speed, sweep_period=p.sweep_period,
        scan_elevation=math.radians(p.scan_elevation_deg), kp=p.kp,
        max_track_speed=p.max_track_speed,
        aim_tolerance=math.radians(p.aim_tolerance_deg),
        settle_time=p.settle_time, target_timeout=p.target_timeout,
        fire_duration=p.fire_duration, cooldown=p.cooldown, armed=p.armed)


class PatrolNode(Node):

    def __init__(self):
        super().__init__('patrol')
        self.params = Params(self, DEFAULTS)
        self.params.refresh()
        self.machine = PatrolStateMachine(config_from_params(self.params.values), self.now())
        self.last_state = None

        self.command_pub = self.create_publisher(TurretCommand, topics.COMMAND, 10)
        self.state_pub = self.create_publisher(String, topics.PATROL_STATE, 10)
        self.fire_client = self.create_client(Fire, topics.FIRE)
        self.create_subscription(AimCommand, topics.AIM, self.on_aim, 10)
        self.create_timer(1.0 / self.params.values.control_rate, self.tick)
        if not self.params.values.armed:
            self.get_logger().warn('DISARMED: will track but never fire (set armed:=true)')

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_aim(self, msg: AimCommand):
        self.machine.update_aim(
            Aim(msg.azimuth, msg.elevation, msg.launch_speed, msg.reachable), self.now())

    def tick(self):
        if self.params.refresh():
            self.machine.config = config_from_params(self.params.values)
        out = self.machine.step(self.now())

        cmd = TurretCommand()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.base_speed = out.base_speed
        cmd.elevation = out.elevation
        self.command_pub.publish(cmd)

        if out.state != self.last_state:
            self.get_logger().info(f'state -> {out.state.value}')
            self.last_state = out.state
        self.state_pub.publish(String(data=out.state.value))

        if out.fire is not None:
            self.fire(out.fire.launch_speed, out.fire.duration)

    def fire(self, launch_speed: float, duration: float):
        if not self.fire_client.service_is_ready():
            self.get_logger().error(f'{topics.FIRE} service not available; not firing')
            return
        request = Fire.Request(launch_speed=launch_speed, duration=duration)
        future = self.fire_client.call_async(request)
        future.add_done_callback(self._on_fire_done)
        self.get_logger().info(f'FIRE: {launch_speed:.2f} m/s for {duration:.2f} s')

    def _on_fire_done(self, future):
        result = future.result()
        if result is None or not result.success:
            msg = result.message if result else 'no response'
            self.get_logger().error(f'fire failed: {msg}')


def main(args=None):
    run_node(PatrolNode, args)
