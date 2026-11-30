uint16 VERSION=1
uint8 HOLD=0
uint8 TRACK=1
uint8 CLAIM=2

std_msgs/Header header
uint64 epoch_id
uint16 schema_version
uint8 mode
string controller
string instance_id
bool allowed
bool conflict
uint32 writers
float64 setpoint_rate_hz
