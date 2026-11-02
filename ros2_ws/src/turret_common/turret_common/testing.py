"""Helpers for ROS-level tests (real nodes + topics + services, in-process)."""

import os
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor


class RosHarness:
    """Spins a set of nodes in one executor; use as a context manager.

        with RosHarness(['--ros-args', '-p', 'armed:=true']) as ros:
            node = ros.add(PatrolNode())
            probe = ros.add(rclpy.create_node('probe'))
            ...
            assert ros.spin_until(lambda: received, timeout=2.0)
    """

    def __init__(self, args=None):
        self.args = args

    def __enter__(self):
        # The nodes use the default context, so (re)initialize that one.
        # `args` are global ROS args, e.g. parameter overrides for every node.
        # colcon runs packages' tests in parallel; a per-process DDS domain
        # keeps one test's messages out of another's.
        rclpy.init(args=self.args, domain_id=1 + os.getpid() % 100)
        self.executor = SingleThreadedExecutor()
        self.nodes = []
        return self

    def add(self, node):
        self.nodes.append(node)
        self.executor.add_node(node)
        return node

    def node(self, name):
        """A bare helper node in this harness's context."""
        return self.add(rclpy.create_node(name))

    def spin_until(self, predicate, timeout=5.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.02)
            if predicate():
                return True
        return False

    def spin_for(self, seconds):
        self.spin_until(lambda: False, timeout=seconds)

    def __exit__(self, *exc):
        for node in self.nodes:
            node.destroy_node()
        self.executor.shutdown()
        rclpy.try_shutdown()
        return False
