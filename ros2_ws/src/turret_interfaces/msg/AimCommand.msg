# Aim solution for the current target, published by the planning node and
# consumed by the patrol node. Angles are turret joint angles, NOT servo PWM —
# the angle -> PWM mapping lives in the hardware layer as parameters.
#
# The camera rotates with the base, so `azimuth` is relative to where the
# turret is pointing right now: it is the remaining base rotation needed.

std_msgs/Header header

# Remaining base rotation about turret +z, radians. 0 = on target, positive = turn CCW (left).
float64 azimuth

# Nozzle angle above horizontal, radians.
float64 elevation

# Required water speed at the nozzle, m/s (mapped to pump duty by the hardware layer).
float64 launch_speed

# Predicted time for the water to reach the target, seconds.
float64 time_of_flight

# Horizontal distance from the azimuth axis to the target, meters.
float64 distance

# False if the ballistics solver found no solution (out of range / outside the
# elevation limits). `azimuth` and `distance` are still valid; the rest is not,
# and the turret must not fire.
bool reachable
