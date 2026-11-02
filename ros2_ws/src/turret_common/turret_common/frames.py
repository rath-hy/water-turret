"""TF frame names shared by every turret node.

Frames follow REP-103: +x forward, +y left, +z up.
"""

# Fixed to the base, at the azimuth axis. TargetLocation is published here.
TURRET_BASE = 'turret_base'

# RealSense optical frame. The camera -> turret_base extrinsic is a parameter
# (measured during calibration), never hardcoded.
CAMERA = 'camera_color_optical_frame'
