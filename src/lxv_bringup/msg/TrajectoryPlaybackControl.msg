# Session-scoped control command for trajectory playback.
# If execution_id is empty, command targets the current active execution.
string execution_id

uint8 command
uint8 CMD_NOP=0
uint8 CMD_PLAY=1
uint8 CMD_PAUSE=2
uint8 CMD_STOP=3
uint8 CMD_SET_DIRECTION=4
uint8 CMD_SET_SPEED_SCALE=5
uint8 CMD_SCRUB_TO_PROGRESS=6

# Used by CMD_SET_DIRECTION. Valid values: +1 (forward), -1 (reverse).
int8 direction

# Used by CMD_SET_SPEED_SCALE. Expected range: [0.0, +inf).
float32 speed_scale

# Used by CMD_SCRUB_TO_PROGRESS. Expected range: [0.0, 1.0].
float32 progress
