"""Planning node: TargetLocation -> AimCommand.

Thin ROS wrapper around planner.plan_aim(); all the math is in planner.py and
ballistics.py so it can be unit-tested without ROS.
"""

from rclpy.node import Node

from turret_common import frames, topics
from turret_common.node_utils import Params, run_node
from turret_interfaces.msg import AimCommand, TargetLocation
from turret_planning.planner import PlannerConfig, plan_aim

DEFAULTS = {
    # Physics + geometry (shared with the simulator through the YAML's /** block)
    'gravity': 9.81,
    'pivot_height': 0.10,       # m, elevation pivot above turret_base origin
    'nozzle_length': 0.08,      # m, pivot -> nozzle tip
    'drag_coefficient': 0.0,    # 1/m, k in a = -k|v|v (0 = ideal parabola)
    # What the hardware can do
    'min_speed': 3.0,           # m/s
    'max_speed': 6.0,           # m/s
    'min_elevation_deg': -20.0,
    'max_elevation_deg': 60.0,
    'allow_high_arc': False,
    'speed_samples': 20,
    # Corrections found by test-firing
    'azimuth_trim_deg': 0.0,
    'elevation_trim_deg': 0.0,
}


class PlanningNode(Node):

    def __init__(self):
        super().__init__('planning')
        self.params = Params(self, DEFAULTS)
        self.config = None
        self.aim_pub = self.create_publisher(AimCommand, topics.AIM, 10)
        self.create_subscription(TargetLocation, topics.TARGET, self.on_target, 10)
        self.get_logger().info(f'{topics.TARGET} -> {topics.AIM}')

    def on_target(self, msg: TargetLocation):
        if self.params.refresh():
            self.config = PlannerConfig.from_params(self.params.values)
        if msg.header.frame_id and msg.header.frame_id != frames.TURRET_BASE:
            self.get_logger().warn(
                f'target in frame "{msg.header.frame_id}", expected '
                f'"{frames.TURRET_BASE}"; ignoring', throttle_duration_sec=5.0)
            return

        p = msg.position
        aim = plan_aim(p.x, p.y, p.z, self.config)

        out = AimCommand()
        out.header = msg.header  # keep the camera timestamp for latency tracking
        out.azimuth = aim.azimuth
        out.distance = aim.distance
        out.reachable = aim.shot is not None
        if aim.shot is not None:
            out.elevation = aim.shot.elevation
            out.launch_speed = aim.shot.launch_speed
            out.time_of_flight = aim.shot.time_of_flight
        else:
            self.get_logger().warn(
                f'no ballistic solution for target at {aim.distance:.2f} m, '
                f'height {p.z:.2f} m', throttle_duration_sec=2.0)
        self.aim_pub.publish(out)


def main(args=None):
    run_node(PlanningNode, args)
