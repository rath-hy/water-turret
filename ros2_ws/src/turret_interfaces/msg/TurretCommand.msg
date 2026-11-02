# Motion command for the turret actuators, published by the patrol node and
# consumed by the hardware bridge (or the simulator). Firing is NOT part of this
# message; it goes through the Fire service so it's always a deliberate act.

std_msgs/Header header

# Base (360° continuous servo) speed, normalized to [-1.0, 1.0].
# Positive = CCW (left), 0 = stop. A continuous servo has no position control,
# so the base is steered by speed; the camera closes the loop.
float64 base_speed

# Elevation joint angle, radians above horizontal.
float64 elevation
