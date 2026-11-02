"""Topic and service names shared by every turret node.

Import these instead of typing topic strings, so a rename happens in one place
and a typo is an ImportError instead of a silently disconnected node.

Data flow (one straight pipeline):

    camera -> perception --TARGET--> planning --AIM--> patrol --COMMAND--> hardware
                                                          \\---FIRE (srv)-->/

The simulator (turret_sim) stands in for both the camera+perception and the
hardware: it publishes TARGET and serves COMMAND / FIRE.
"""

# turret_interfaces/TargetLocation — the detected target, in turret_base
TARGET = '/turret/target'

# turret_interfaces/AimCommand — ballistic solution for the current target
AIM = '/turret/aim'

# turret_interfaces/TurretCommand — base speed + elevation for the actuators
COMMAND = '/turret/command'

# turret_interfaces/srv/Fire — run the pump for a burst
FIRE = '/turret/fire'

# std_msgs/String — current patrol state name (e.g. 'SCANNING')
PATROL_STATE = '/turret/patrol_state'

# sensor_msgs/Image — camera image annotated with detections
DEBUG_IMAGE = '/turret/debug_image'

# visualization_msgs/MarkerArray — RViz markers (targets, water stream)
MARKERS = '/turret/markers'

# sensor_msgs/JointState — standard topic read by robot_state_publisher
JOINT_STATES = '/joint_states'
