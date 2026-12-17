std_msgs/Header header

# Health state of the global localization pipeline.
uint8 VALID=0
uint8 DEGRADED=1
uint8 RECOVERING=2
uint8 INVALID=3
uint8 state

# Normalised RTK fix type after the adapter's quality classification.
uint8 NO_FIX=0
uint8 SINGLE=1
uint8 FLOAT=2
uint8 FIXED=3
uint8 rtk_fix_type

# True only after the single-antenna heading has been initialised (preset
# yaw or a successful short straight-line COG calibration).
bool heading_initialized

# Planar position variance trace (sigma_x^2 + sigma_y^2) and yaw variance.
float64 pos_cov
float64 yaw_cov

# Age of the last accepted RTK sample (seconds).
float64 pose_age

# Human readable reason for the current state.
string message
