# Robot state -> /safe_rover/status (F-06, F-08, F-13)
uint8 STATE_IDLE=0
uint8 STATE_PATROLLING=1
uint8 STATE_PAUSED=2
uint8 STATE_DONE=3
uint8 STATE_ERROR=4

std_msgs/Header header
uint8 state                    # STATE_*
string current_point           # patrol point name, e.g. P1
int32 current_lap
string error_code              # NAV_FAILED, ARM_POSE_FAILED, CAMERA_LOST ... empty if none
