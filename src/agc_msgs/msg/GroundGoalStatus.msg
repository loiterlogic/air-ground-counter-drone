uint16 VERSION=1
uint8 TARGET_LOST=0
uint8 FIXED_GOAL=1
uint8 TARGET_FRESH=2
uint8 HOLD_LAST_VALID=3
uint8 EXPIRED=4

std_msgs/Header header
int32 epoch_id -1
uint16 schema_version
bool valid
uint8 reason
builtin_interfaces/Time source_stamp
float64 target_age_s
uint32 revision
string target_id
