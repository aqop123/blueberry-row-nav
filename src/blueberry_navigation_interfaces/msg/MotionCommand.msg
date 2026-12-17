std_msgs/Header header

# Control sources.  SAFETY always wins.  MANUAL outranks autonomous sources.
# ROW_NAV and GLOBAL_AISLE have the same priority and are mutually exclusive;
# the manager selects one explicitly through /motion_arbiter/select_source.
uint8 SAFETY=0
uint8 MANUAL=1
uint8 ROW_NAV=2
uint8 GLOBAL_AISLE=3
uint8 source

# Optional mode tag used for diagnostics and for the single-axis invariant.
uint8 MODE_IDLE=0
uint8 MODE_ALIGN=1
uint8 MODE_MOVE=2
uint8 MODE_CORRECT=3
uint8 MODE_SETTLE=4
uint8 MODE_SAFETY_STOP=5
uint8 mode

geometry_msgs/Twist twist

string reason
