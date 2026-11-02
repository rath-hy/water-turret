# Aim solution, published by the planning node and consumed by the
# hardware/Arduino layer. Angles are turret joint angles, NOT servo PWM —
# the angle -> PWM mapping lives in the hardware layer as parameters.

std_msgs/Header header

# Base rotation about turret +z, radians. 0 = turret +x, positive = CCW (left).
float64 azimuth

# Nozzle angle above horizontal, radians.
float64 elevation

# Required water speed at the nozzle, m/s (mapped to pump pressure downstream).
float64 launch_speed

# False if the ballistics solver found no solution (out of range); the other
# fields are then undefined and the turret must not fire.
bool reachable
