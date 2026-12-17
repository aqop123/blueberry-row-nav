std_msgs/Header header

uint8 NO_FIX=0
uint8 SINGLE=1
uint8 FLOAT=2
uint8 FIXED=3
uint8 fix_type

# False when the driver reports no solution; the position fields are then
# meaningless and must not be used as an observation.
bool valid

# Planar position in the greenhouse map frame (metres, local ENU).
float64 x
float64 y
float64 z

# Row-major 3x3 planar covariance for (x, y, z).
float64[9] covariance
