# Commands between the conventional ros2_control backend and its Isaac bridge.
# This interface is for simulation adapters, not application-level gripping.
uint32 protocol_version
uint8 BIND=0
uint8 MOVE=1
uint8 STOP=2
uint8 RECOVER=3
uint8 HEARTBEAT=4
# Protocol 2, RG2-FT only. Position uses native width; velocity is mechanism rad/s.
uint8 REALTIME_POSITION=5
uint8 REALTIME_VELOCITY=6
uint8 operation
string<=32 model
# 2FG7/2FG14: standard_outward or standard_inward. RG2/RG6: standard_rg or x_rg.
# 2FG7 experimental aluminum tips: aluminum_outward or aluminum_inward.
# RG2-FT: standard_rg2ft.
string<=64 configuration
string<=128 simulation_id
string<=128 client_id
# Increasing operation ID, unchanged when retrying the same operation.
uint64 sequence
# Increasing packet ID and a recently received simulator sample.
uint64 heartbeat
uint64 state_sequence
# Correlation with the controller's Move, Stop or recovery request.
uint64 request_sequence
# Full aperture target, in metres. Used only by MOVE.
float64 position
# Simulated one-jaw force target (2FG7: 20-140 N; 2FG14: 40-280 N).
# RG requires positive force, at most 40 N (RG2) or 120 N (RG6).
# Full aperture speed is in m/s for 2FG. RG requires zero (no speed control).
# ROS resolves zero action force to its model default before sending MOVE.
float64 force_n
float64 speed_m_s
float64 mechanism_angular_velocity
