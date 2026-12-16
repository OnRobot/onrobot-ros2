# Standalone Isaac joint-drive session status, published after physics advances.
uint64 epoch
string joint_name
# Both IDs are zero until this session has applied a Stop.
uint64 client_id
uint64 stop_id
# Installed physical hold position in SI (m or rad), or NaN without a Stop.
float64 hold_position
