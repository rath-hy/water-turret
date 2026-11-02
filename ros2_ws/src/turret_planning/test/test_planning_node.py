"""ROS-level test: TargetLocation in on /turret/target -> AimCommand out on /turret/aim."""

import math

from turret_common import frames, topics
from turret_common.testing import RosHarness
from turret_interfaces.msg import AimCommand, TargetLocation
from turret_planning.planning_node import PlanningNode


def publish_and_collect(target_xyz, frame_id=frames.TURRET_BASE):
    with RosHarness() as ros:
        ros.add(PlanningNode())
        probe = ros.node('probe')
        received = []
        probe.create_subscription(AimCommand, topics.AIM, received.append, 10)
        pub = probe.create_publisher(TargetLocation, topics.TARGET, 10)
        msg = TargetLocation()
        msg.header.frame_id = frame_id
        msg.position.x, msg.position.y, msg.position.z = target_xyz
        ros.spin_until(lambda: pub.get_subscription_count() > 0, 2.0)
        pub.publish(msg)
        ros.spin_until(lambda: received, 2.0)
        return received


def test_publishes_aim_for_reachable_target():
    received = publish_and_collect((1.5, 1.5, 0.0))
    assert len(received) == 1
    aim = received[0]
    assert aim.reachable
    assert math.isclose(aim.azimuth, math.pi / 4, abs_tol=1e-6)
    assert math.isclose(aim.distance, math.hypot(1.5, 1.5), abs_tol=1e-6)
    assert aim.launch_speed > 0 and aim.time_of_flight > 0


def test_reports_unreachable_target():
    received = publish_and_collect((40.0, 0.0, 0.0))
    assert received and not received[0].reachable


def test_ignores_target_in_wrong_frame():
    assert publish_and_collect((2.0, 0.0, 0.0), frame_id='camera_link') == []
