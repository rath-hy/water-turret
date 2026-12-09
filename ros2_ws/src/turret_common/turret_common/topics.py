"""Topic names shared by every turret node.

Import these instead of typing topic strings, so a rename happens in one place
and a typo is an ImportError instead of a silently disconnected node.

    camera -> perception --TARGET--> control_loop --COMMAND--> serial_bridge
                                          ^                       |
                                          +-------ELEVATION-------+
"""

# turret_interfaces/TargetLocation — the detected target, in turret_base
TARGET = '/turret/target'

# sensor_msgs/Image — camera image annotated with detections
DEBUG_IMAGE = '/turret/debug_image'

# turret_interfaces/TurretCommand — relative aim command for the Arduino
COMMAND = '/turret/command'

# turret_interfaces/srv/Pump — run the air pump (service, handled by serial_bridge)
PUMP = '/turret/pump'

# std_msgs/Float32 — gun elevation, degrees above level (+ = up), from the
# Arduino's 'OK pitch=' replies. control_loop needs it for projectile motion.
ELEVATION = '/turret/elevation'
