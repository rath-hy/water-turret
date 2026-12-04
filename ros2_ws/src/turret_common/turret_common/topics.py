"""Topic names shared by every turret node.

Import these instead of typing topic strings, so a rename happens in one place
and a typo is an ImportError instead of a silently disconnected node.

    camera -> perception --TARGET--> (planning, added later)
"""

# turret_interfaces/TargetLocation — the detected target, in turret_base
TARGET = '/turret/target'

# sensor_msgs/Image — camera image annotated with detections
DEBUG_IMAGE = '/turret/debug_image'
