std_msgs/Header header
bool valid
float64 x
float64 y
float64 theta
GridCell cell
float64 pixel_u
float64 pixel_v
bool manual  # true while valid is false and x/y is the position the user clicked; the marker is searched there
