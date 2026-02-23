builtin_interfaces/Time stamp
string execution_id

uint8 state
uint8 STATE_IDLE=0
uint8 STATE_ARMED=1
uint8 STATE_RUNNING=2
uint8 STATE_PAUSED=3
uint8 STATE_COMPLETING=4
uint8 STATE_DONE=5
uint8 STATE_FAULT=6

bool has_trajectory
bool playing
int8 direction
float32 speed_scale
float32 progress
uint32 nearest_index
float64 terminal_error_norm
float64 command_speed_norm
string detail
