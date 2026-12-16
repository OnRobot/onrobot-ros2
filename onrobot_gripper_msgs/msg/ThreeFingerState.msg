# Conventional 3FG feedback. Diameters and velocity use metres and metres/second.
std_msgs/Header header
string model
string task_resource
uint64 sample_sequence
float64 sample_age
bool valid
float64 external_diameter
float64 internal_diameter
float64 velocity
float64 minimum_external_diameter
float64 maximum_external_diameter
float64 minimum_internal_diameter
float64 maximum_internal_diameter
# Last device force setting, in percent. This is not a measured contact force.
bool force_percent_valid
float64 force_percent
bool busy
bool grip_detected
bool force_grip_detected
bool calibration_valid
bool grip_lost
bool controller_active
bool ready
# False for the Isaac Move-only evaluation backend.
bool grip_supported
bool move_obstructed
bool command_active
bool stopping
uint64 applied_command_sequence
uint64 stop_ack_sequence
string status
