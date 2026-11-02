"""Topic names shared by every turret node.

Import these instead of typing topic strings, so a rename happens in one place
and a typo is an ImportError instead of a silently disconnected node.

    perception --TARGET--> patrol, planning
    planning   --AIM-----> hardware (Arduino bridge)
    patrol     --PATROL_STATE--> (monitoring / RViz)
"""

# turret_interfaces/TargetLocation
TARGET = '/turret/target'

# turret_interfaces/AimCommand
AIM = '/turret/aim'

# std_msgs/String, one of the patrol state names (e.g. 'SCANNING')
PATROL_STATE = '/turret/patrol_state'
