# Measured conventional simulation state. position/velocity are full aperture SI.
std_msgs/Header header
uint32 protocol_version
# Model and fixed configuration must match ConventionalSimCommand.
string<=32 model
string<=64 configuration
string<=128 simulation_id
string<=128 client_id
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
uint8 GRASPED=4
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
string<=512 reason
# Opposing physical joints, driven then mimic. 2FG: stroke m and m/s.
# RG: finger_joint and left_outer_proximal_finger_joint angles rad and rad/s.
# RG2-FT: right outer joint and negated left outer joint, in rad and rad/s.
# Stop/recovery receipts require every moving mimic joint to be stopped too.
float64[2] finger_positions
float64[2] finger_velocities
# Simulated normal-force magnitude at the sensor jaw, never drive effort.
float64 force_n
bool in_contact
# ParallelControlMode: 0 idle, 1 conventional, 2 realtime position, 3 realtime velocity.
uint8 active_mode
