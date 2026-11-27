###############################################################
# Clearance between the robot's rectangular footprint and the
# nearest obstacle in each sector around it, derived from one
# point cloud.
#
# A sector is a piece of the footprint's perimeter and the area
# outside it. Sector 0 is at the middle of the front and the index
# increases counter-clockwise when viewed from above:
#
#                    front (+X)
#          3   2 |  1 |  0 | 23 | 22  21
#          4   +------------------+   20
#          5   |                  |   19
#   left   6   |                  |   18   right
#   (+Y)   7   |                  |   17
#          8   +------------------+   16
#          9  10 | 11 | 12 | 13 | 14  15
#                       rear
#
# Each face is split into 3 equal segments, and each corner into 3
# wedges of 30 degrees.
###############################################################

uint8 SECTOR_COUNT=24

# Stamp of the source point cloud, and the frame in which the obstacles are expressed.
std_msgs/Header header

ClearanceSector[24] sectors
