# Commands between the 3FG ros2_control backend and its Isaac bridge.
# This interface is for simulation adapters, not application-level gripping.
uint32 protocol_version
uint8 BIND=0
uint8 MOVE=1
uint8 STOP=2
uint8 RECOVER=3
uint8 HEARTBEAT=4
uint8 operation
string model
# Stock mounting position and tip, for example "2:13_silicone".
string configuration
string simulation_id
string client_id
# Increasing operation ID, unchanged when retrying the same operation.
uint64 sequence
# Increasing packet ID and a recently received simulator sample.
uint64 heartbeat
uint64 state_sequence
# Correlation with the controller's Move, Stop or recovery request.
uint64 request_sequence
# Physical finger_angle target, in radians. Used only by MOVE.
float64 position
