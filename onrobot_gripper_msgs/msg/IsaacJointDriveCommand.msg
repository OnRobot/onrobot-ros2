# Internal to the standalone Isaac joint-drive bridge and its ros2_control adapter.
uint8 STOP=1
uint8 TARGET=2
uint8 operation
uint64 epoch
uint64 client_id
# Increases on Stop. A target carries the ID of the last applied Stop.
uint64 stop_id
string joint_name
# Physical joint position and velocity in SI (m or rad, m/s or rad/s).
# NaN denotes an unused field. STOP carries two NaNs.
float64 position
float64 velocity
