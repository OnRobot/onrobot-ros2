# Measured 3FG simulation state. No grip force is measured by this interface.
std_msgs/Header header
uint32 protocol_version
string model
string configuration
string simulation_id
string client_id
uint64 sample_sequence
bool valid
# Ready for commands; may be true while an existing Move is running.
bool ready
bool faulted
bool recovery_ready
float64 position
float64 velocity
float64 minimum_position
float64 maximum_position
uint8 IDLE=0
uint8 MOVING=1
uint8 STOPPING=2
uint8 REACHED=3
uint8 OBSTRUCTED=4
uint8 FAULT=5
uint8 motion
uint64 command_sequence
uint64 applied_request
uint64 rejected_request
uint64 stop_ack
uint64 recovery_request
# Recovery result and reason use the same values as RecoveryState.
uint8 recovery_result
uint8 recovery_reason
string reason
