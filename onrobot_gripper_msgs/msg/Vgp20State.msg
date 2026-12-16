# Four channels in order A, B, C, D. Percent vacuum is not holding force.
# header.stamp is host system time when response_age was calculated, before publication.
std_msgs/Header header
bool connected
bool faulted
bool feedback_valid
# Elapsed steady time since the SDK received this response at the host.
builtin_interfaces/Duration response_age
uint64 sample_sequence
float64[4] vacuum_percent
uint8 GRIP_NOT_DETECTED=0
uint8 GRIP_DETECTED=1
uint8 GRIP_TIMED_OUT=2
uint8 GRIP_LOST=3
uint8 RELEASE_NOT_COMPLETE=0
uint8 RELEASE_COMPLETE=1
uint8 RELEASE_FAILED=2
uint8 RELEASE_UNKNOWN=3
uint8 STATUS_UNAVAILABLE=255
uint8[4] grip_status
uint8[4] release_status
# Busy and device-fault flags require feedback_valid. faulted remains latched
# after a communication or device fault until explicit recovery succeeds.
bool busy
bool supply_fault
bool quick_changer_fault
float64 pump_current_a
float64 electronics_current_a
float64 voltage_24v_v
float64 voltage_5v_v
float64 temperature_c
uint64 requested_command_sequence
uint64 applied_command_sequence
uint64 rejected_command_sequence
uint64 requested_recovery_sequence
uint64 completed_recovery_sequence
bool recovery_succeeded
string fault_message
