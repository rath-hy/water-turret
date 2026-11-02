# A detected target, published by the perception node.
#
# header.stamp    = capture time of the camera frame the detection came from
# header.frame_id = frame that `position` is expressed in. Perception should
#                   publish in "turret_base" (see turret_common/frames.py) so
#                   downstream nodes never have to know about the camera.

std_msgs/Header header

# How the target was detected.
uint8 SOURCE_ARUCO = 0
uint8 SOURCE_COLOR = 1
uint8 source

# ArUco marker ID, or -1 when source == SOURCE_COLOR.
int32 marker_id

# Target center in header.frame_id, meters.
# Turret frame convention (REP-103): +x forward, +y left, +z up.
geometry_msgs/Point position

# Approximate physical size of the target, meters (0.0 if unknown).
float32 width
float32 height

# Detection confidence in [0.0, 1.0].
float32 confidence
