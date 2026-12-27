std_msgs/Header header
# When false, alert is false and all target fields are zero.
bool valid
bool alert
uint32 id
# Position (m) and velocity (m/s) in header.frame_id.
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
# Positive for approach (m/s), time to closest approach (s), miss distance (m).
float64 closing_speed
float64 time_to_closest
float64 miss_distance
