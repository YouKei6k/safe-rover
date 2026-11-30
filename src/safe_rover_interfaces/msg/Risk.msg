# Risk event -> /safe_rover/risk (F-04)
uint8 LEVEL_NORMAL=0
uint8 LEVEL_CAUTION=1
uint8 LEVEL_DANGER=2

std_msgs/Header header
uint8 level                    # LEVEL_*
string type                    # NO_HELMET, NO_VEST, NO_PPE, PROXIMITY, ZONE, POSTURE, NEED_CHECK
float32 distance               # worker-excavator distance (m), -1.0 if not used
string image_path              # saved capture image
string description             # short text for the admin screen
