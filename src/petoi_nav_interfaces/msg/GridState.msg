uint8 FREE=0
uint8 OBSTACLE=1
uint8 ROBOT=2
uint8 GOAL=3

std_msgs/Header header
uint32 rows
uint32 cols
float64 width_m
float64 height_m
uint8[] cells
float64[] walls  # lines that must not be crossed, flat [x1, y1, x2, y2, ...] in field coordinates (m)
