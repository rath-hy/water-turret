"""Simulator node: stands in for camera + perception + hardware.

    publishes  topics.TARGET (TargetLocation)   what the "camera" sees
               topics.JOINT_STATES              for robot_state_publisher / RViz
               topics.MARKERS                   targets + water stream
    subscribes topics.COMMAND (TurretCommand)   from patrol
    serves     topics.FIRE (Fire)               from patrol

Run it with planning + patrol (sim.launch.py) and watch the turret hunt
targets in RViz. All the physics is in world.py.
"""

import math

from geometry_msgs.msg import Point, TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from turret_common import frames, topics
from turret_common.node_utils import Params, run_node
from turret_interfaces.msg import TargetLocation, TurretCommand
from turret_interfaces.srv import Fire
from turret_planning.ballistics import TurretGeometry
from turret_sim.world import SimConfig, SimWorld

DEFAULTS = {
    # Shared physics/geometry (same keys as the planning node)
    'gravity': 9.81,
    'pivot_height': 0.10,
    'nozzle_length': 0.08,
    'drag_coefficient': 0.0,
    # Turret
    'base_max_rate': 3.0,           # rad/s at full base speed
    'elevation_slew_rate': 4.0,     # rad/s
    'speed_error': 0.0,             # fractional launch-speed error (pump miscalibration)
    # Camera
    'camera_hfov_deg': 69.0,
    'camera_vfov_deg': 42.0,
    'max_range': 6.0,
    'noise_std': 0.01,              # m
    'detection_rate': 15.0,         # Hz
    # Targets: flat list of x, y, z triples in the world frame
    'target_positions': [2.0, 1.0, 0.0, -1.5, 2.0, 0.2],
    'target_radius': 0.10,
    'respawn_on_hit': True,
    'seed': 0,
    'physics_rate': 50.0,           # Hz
}


def config_from_params(p) -> SimConfig:
    return SimConfig(
        geometry=TurretGeometry(p.pivot_height, p.nozzle_length),
        gravity=p.gravity, drag=p.drag_coefficient,
        base_max_rate=p.base_max_rate, elevation_slew_rate=p.elevation_slew_rate,
        hfov=math.radians(p.camera_hfov_deg), vfov=math.radians(p.camera_vfov_deg),
        max_range=p.max_range, noise_std=p.noise_std, target_radius=p.target_radius,
        speed_error=p.speed_error, respawn_on_hit=p.respawn_on_hit)


class SimNode(Node):

    def __init__(self):
        super().__init__('sim')
        self.params = Params(self, DEFAULTS)
        p = self.params.values
        flat = list(p.target_positions)
        if len(flat) % 3:
            raise ValueError('target_positions must be x, y, z triples')
        targets = [tuple(flat[i:i + 3]) for i in range(0, len(flat), 3)]
        self.world = SimWorld(config_from_params(p), targets, seed=p.seed or None)
        self.command = TurretCommand()
        self.last_shot = None

        self.target_pub = self.create_publisher(TargetLocation, topics.TARGET, 10)
        self.joint_pub = self.create_publisher(JointState, topics.JOINT_STATES, 10)
        self.marker_pub = self.create_publisher(MarkerArray, topics.MARKERS, 10)
        self.create_subscription(TurretCommand, topics.COMMAND, self.on_command, 10)
        self.create_service(Fire, topics.FIRE, self.on_fire)

        self.dt = 1.0 / p.physics_rate
        self.create_timer(self.dt, self.physics_tick)
        self.create_timer(1.0 / p.detection_rate, self.detection_tick)
        self.create_timer(0.1, self.publish_markers)

        self.tf_static = StaticTransformBroadcaster(self)
        world_to_base = TransformStamped()
        world_to_base.header.stamp = self.get_clock().now().to_msg()
        world_to_base.header.frame_id = frames.WORLD
        world_to_base.child_frame_id = frames.BASE_LINK
        world_to_base.transform.rotation.w = 1.0
        self.tf_static.sendTransform(world_to_base)
        self.get_logger().info(f'simulating {len(targets)} target(s)')

    def on_command(self, msg: TurretCommand):
        self.command = msg

    def physics_tick(self):
        if self.params.refresh():
            self.world.config = config_from_params(self.params.values)
        self.world.step(self.dt, self.command.base_speed, self.command.elevation)
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = [frames.AZIMUTH_JOINT, frames.ELEVATION_JOINT]
        js.position = [self.world.yaw, self.world.elevation]
        self.joint_pub.publish(js)

    def detection_tick(self):
        seen = self.world.nearest_visible()
        if seen is None:
            return
        _, (x, y, z) = seen
        msg = TargetLocation()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frames.TURRET_BASE
        msg.source = TargetLocation.SOURCE_ARUCO
        msg.marker_id = 0
        msg.position.x, msg.position.y, msg.position.z = x, y, z
        msg.width = msg.height = 2.0 * self.world.config.target_radius
        msg.confidence = 1.0
        self.target_pub.publish(msg)

    def on_fire(self, request: Fire.Request, response: Fire.Response):
        result = self.world.fire(request.launch_speed)
        self.last_shot = result
        if result.hit_index is not None:
            response.message = (f'HIT target {result.hit_index} '
                                f'(total hits: {sum(self.world.hits)})')
        else:
            response.message = f'MISS by {result.miss_distance:.2f} m'
        response.success = True
        self.get_logger().info(response.message)
        return response

    # -- RViz -----------------------------------------------------------------

    def publish_markers(self):
        stamp = self.get_clock().now().to_msg()
        markers = MarkerArray()
        for i, (x, y, z) in enumerate(self.world.targets):
            m = Marker()
            m.header.frame_id = frames.WORLD
            m.header.stamp = stamp
            m.ns, m.id, m.type = 'targets', i, Marker.SPHERE
            m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 2.0 * self.world.config.target_radius
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.2, 0.2, 0.9
            markers.markers.append(m)

        if self.last_shot is not None:
            m = Marker()
            m.header.frame_id = frames.WORLD
            m.header.stamp = stamp
            m.ns, m.id, m.type = 'water', 0, Marker.LINE_STRIP
            m.pose.orientation.w = 1.0
            m.scale.x = 0.02
            m.color.r, m.color.g, m.color.b, m.color.a = 0.2, 0.5, 1.0, 0.9
            m.points = [Point(x=p[0], y=p[1], z=p[2]) for p in self.last_shot.points[::4]]
            m.lifetime = Duration(seconds=1.5).to_msg()
            markers.markers.append(m)
            self.last_shot = None   # draw each shot once; lifetime keeps it visible
        self.marker_pub.publish(markers)


def main(args=None):
    run_node(SimNode, args)
