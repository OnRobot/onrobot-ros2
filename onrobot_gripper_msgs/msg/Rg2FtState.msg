# Publication time in ROS time, never sensor acquisition time. frame_id is empty.
std_msgs/Header header
bool publication_time_available
# Host response receipt in ROS time; retained on republication. The motion
# driver converts its steady-clock receipt time when first publishing a response.
# In Isaac this is the simulation acquisition time, retained if physics pauses.
builtin_interfaces/Time received_time
bool received_time_available
string capture_id
uint64 response_sequence
uint64 publication_sequence
bool response_available
float64 response_age_s
bool response_recent
bool connected
bool transport_fault
# Sanitized semantic description. Any connection/identity/read failure is latched.
string fault_reason
Rg2FtForceTorque left_force_torque
Rg2FtForceTorque right_force_torque
Rg2FtProximity left_proximity
Rg2FtProximity right_proximity
# RG2-FT fingertip opening as reported by the device. ROS adds no offset.
# Response age is not sensor acquisition time.
# Isaac uses measured joint position with the ROS native-width mapping.
float64 native_width_m
bool busy
bool grip_detected
bool mechanics_usable
# Recording provenance. collector_version identifies the hardware collector version
# or, in Isaac, the simulated collector and its measurement convention.
# Firmware/serial identity is unavailable; wrench topics identify their frames.
string sdk_build_identity
string collector_version
string messages_version
uint32 poll_period_ms
uint32 publish_period_ms
uint32 freshness_timeout_ms
uint32 response_stale_timeout_ms
uint32 connect_timeout_ms
uint32 read_timeout_ms
