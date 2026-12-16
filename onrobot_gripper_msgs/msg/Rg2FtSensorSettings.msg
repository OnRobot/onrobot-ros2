# Configuration readback, separate from live sensor measurements.
std_msgs/Header header
string capture_id
bool available
float64 readback_age_s
float64 left_proximity_offset_m
float64 right_proximity_offset_m
# True only when this launch permits explicit settings requests.
bool write_enabled
bool operation_pending
