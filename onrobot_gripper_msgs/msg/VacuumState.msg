# Vacuum feedback is a percentage of atmospheric pressure, not grip force.
# A fresh response has no device acquisition timestamp or seal confirmation.
std_msgs/Header header
string model
bool connected
bool faulted
bool feedback_valid
builtin_interfaces/Duration response_age
uint64 sample_sequence
float64[2] vacuum_percent
float64 current_24v_a
float64 voltage_24v_v
float64 voltage_5v_v
float64 temperature_c
float64 pump_speed_rpm
uint64 requested_command_sequence
uint64 applied_command_sequence
uint64 rejected_command_sequence
uint64 requested_recovery_sequence
uint64 completed_recovery_sequence
bool recovery_succeeded
string fault_message
