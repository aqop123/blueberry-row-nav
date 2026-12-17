string segment_id

# 0: AISLE_SEGMENT (public aisle), 1: ROW_SEGMENT (inside a row).
uint8 AISLE_SEGMENT=0
uint8 ROW_SEGMENT=1
uint8 segment_type

string corridor_id
string start_node
string goal_node

geometry_msgs/Point start_position
geometry_msgs/Point goal_position

# Global heading the robot must face while following this segment (rad).
float64 target_heading

# Expected travel distance (m).
float64 expected_length
