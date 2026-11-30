# The embedded header.stamp is the source sample time. Ignore odom when valid is false.
uint16 VERSION=1
uint16 schema_version
int32 epoch_id -1
bool valid
nav_msgs/Odometry odom
