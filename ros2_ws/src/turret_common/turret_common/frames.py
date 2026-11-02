"""TF frame and joint names shared by every turret node.

Frames follow REP-103: +x forward, +y left, +z up.

    world (sim only)
    └── base_link          fixed to the ground / table
        └── turret_base    rotates with the azimuth joint (continuous servo)
            ├── barrel     rotates with the elevation joint (180° servo)
            └── turret_camera   camera mount (the camera rotates with the base)
"""

WORLD = 'world'

# Fixed base of the turret, on the azimuth axis.
BASE_LINK = 'base_link'

# Rotating platform, origin on the azimuth axis at base_link height.
# TargetLocation is published here, so atan2(y, x) is the remaining rotation.
TURRET_BASE = 'turret_base'

# Elevation link; origin at the elevation pivot, +x along the nozzle.
BARREL = 'barrel'

# Camera body frame (REP-103 axes) at the camera's optical center. We publish
# it ourselves from the perception extrinsic parameters, for RViz only.
TURRET_CAMERA = 'turret_camera'

# Joint names (URDF + /joint_states).
AZIMUTH_JOINT = 'azimuth'
ELEVATION_JOINT = 'elevation'
