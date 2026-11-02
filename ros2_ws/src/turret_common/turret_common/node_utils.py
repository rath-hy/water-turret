"""Small helpers shared by every turret node."""

from types import SimpleNamespace

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException


class Params:
    """Declares a node's parameters and keeps a snapshot of their values.

    Every hardware-specific number lives in a parameter, so it can come from
    config/turret.yaml or be tuned live with `ros2 param set`. Usage:

        self.params = Params(self, {'max_speed': 6.0, ...})
        ...
        if self.params.refresh():      # True on first call and after any change
            self.rebuild_config(self.params.values)

    Defaults set each parameter's type: write 1.0, not 1, for a float, or a
    float in the YAML will be rejected.
    """

    def __init__(self, node, defaults):
        self._node = node
        self._names = list(defaults)
        for name, value in defaults.items():
            node.declare_parameter(name, value)
        self._dirty = True
        self.values = SimpleNamespace()
        node.add_on_set_parameters_callback(self._on_set)
        self.refresh()
        self._dirty = True  # so the node's first refresh() also returns True

    def _on_set(self, _params):
        # Called *before* the new values are stored; just flag them for re-read.
        self._dirty = True
        return SetParametersResult(successful=True)

    def refresh(self):
        """Re-read the values if anything changed. Returns True if it did."""
        if not self._dirty:
            return False
        self._dirty = False
        self.values = SimpleNamespace(
            **{n: self._node.get_parameter(n).value for n in self._names})
        return True


def run_node(node_class, args=None):
    """Standard main(): init, spin until Ctrl-C, clean up.

    If the node has a `shutdown()` method it's called first, e.g. so the
    hardware bridge can stop the motors.
    """
    rclpy.init(args=args)
    node = node_class()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if hasattr(node, 'shutdown'):
            node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
