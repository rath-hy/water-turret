# A relative aiming command, published by control_loop on /turret/command.
# serial_bridge forwards it to the Arduino unchanged.

std_msgs/Header header

# Change in gun (elevation) angle, degrees. + = up.
# The Arduino adds this to its current angle and clamps to 0-180.
float32 delta_elevation_deg

# Base rotation speed, -1.0 (full right) to 1.0 (full left). 0.0 = stop.
float32 base_speed
