"""ROS-level test: aims in -> commands out, and the Fire service gets called."""

from turret_common import topics
from turret_common.testing import RosHarness
from turret_interfaces.msg import AimCommand, TurretCommand
from turret_interfaces.srv import Fire
from turret_patrol.patrol_node import PatrolNode

ARGS = ['--ros-args', '-p', 'armed:=true', '-p', 'settle_time:=0.2']


def test_scans_then_fires_at_steady_target():
    with RosHarness(ARGS) as ros:
        ros.add(PatrolNode())
        probe = ros.node('probe')
        commands, fire_requests = [], []
        probe.create_subscription(TurretCommand, topics.COMMAND, commands.append, 10)

        def fake_fire(request, response):
            fire_requests.append(request)
            response.success = True
            return response
        probe.create_service(Fire, topics.FIRE, fake_fire)

        # No target: scanning, base turning.
        assert ros.spin_until(lambda: len(commands) > 3, 2.0)
        assert commands[-1].base_speed > 0.0

        # Steady, reachable, on-target aim -> one Fire call.
        aim_pub = probe.create_publisher(AimCommand, topics.AIM, 10)
        aim = AimCommand(azimuth=0.0, elevation=0.4, launch_speed=5.5, reachable=True)

        def feed():
            aim_pub.publish(aim)
            return bool(fire_requests)
        assert ros.spin_until(feed, 3.0)
        assert fire_requests[0].launch_speed == 5.5
        assert commands[-1].base_speed == 0.0
        assert abs(commands[-1].elevation - 0.4) < 1e-9
