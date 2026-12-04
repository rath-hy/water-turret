"""TF frame names shared by every turret node.

Frames follow REP-103: +x forward, +y left, +z up.

    turret_base        rotates with the base; TargetLocation is published here
    └── turret_camera  camera mount (the camera rotates with the base)
"""

# Rotating platform, origin on the azimuth axis.
# TargetLocation is published here, so atan2(y, x) is the remaining rotation.
TURRET_BASE = 'turret_base'

# Camera body frame (REP-103 axes) at the camera's optical center. Published by
# perception from its extrinsic parameters.
TURRET_CAMERA = 'turret_camera'
