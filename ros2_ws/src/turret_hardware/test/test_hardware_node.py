"""ROS-level test of the hardware bridge in dry-run mode (no Arduino)."""

import math

from sensor_msgs.msg import JointState

from turret_common import topics
from turret_common.testing import RosHarness
from turret_hardware.hardware_node import HardwareNode
from turret_interfaces.msg import TurretCommand
from turret_interfaces.srv import Fire


def call(ros, client, request):
    assert client.wait_for_service(timeout_sec=2.0)
    future = client.call_async(request)
    assert ros.spin_until(future.done, 2.0)
    return future.result()


def test_fire_service_and_busy_rejection():
    with RosHarness(['--ros-args', '-p', 'port:=""']) as ros:
        ros.add(HardwareNode())
        client = ros.node('probe').create_client(Fire, topics.FIRE)
        first = call(ros, client, Fire.Request(launch_speed=5.0, duration=0.5))
        assert first.success, first.message
        second = call(ros, client, Fire.Request(launch_speed=5.0, duration=0.5))
        assert not second.success
        assert 'already firing' in second.message


def test_joint_states_follow_commands():
    with RosHarness(['--ros-args', '-p', 'port:=""']) as ros:
        ros.add(HardwareNode())
        probe = ros.node('probe')
        states = []
        probe.create_subscription(JointState, topics.JOINT_STATES, states.append, 10)
        pub = probe.create_publisher(TurretCommand, topics.COMMAND, 10)
        cmd = TurretCommand(base_speed=0.5, elevation=0.3)

        def keep_publishing():
            pub.publish(cmd)
            return len(states) > 10
        assert ros.spin_until(keep_publishing, 3.0)
        last = states[-1]
        assert math.isclose(last.position[1], 0.3)
        assert last.position[0] > 0.0     # dead-reckoned azimuth moved CCW
