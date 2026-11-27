# No trustworthy measurement. This is not the same as free space. It is the zero value, so a
# default-constructed sector is never mistaken for a measurement.
uint8 STATUS_UNKNOWN=0
# clearance and obstacle describe the nearest return in this sector.
uint8 STATUS_VALID=1

# Horizontal distance from the robot's footprint to the nearest obstacle. [m]
# NaN unless status is STATUS_VALID.
float32 clearance

# The obstacle itself, in the frame of the enclosing message's header. [m]
# Only meaningful when status is STATUS_VALID.
geometry_msgs/Point32 obstacle

uint8 status
