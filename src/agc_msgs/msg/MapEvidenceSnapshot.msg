uint16 VERSION=1
uint16 schema_version
int32 epoch_id -1
bool valid
bool self_occlusion_refresh
nav_msgs/OccupancyGrid geometry
float64 resolution_m
agc_msgs/MapSourceStatus sources
float64 camera_max_age_s
float64 lidar_max_age_s
agc_msgs/MapSelfOcclusion self_occlusion
uint32[] external_candidates
string obstacle_source
string scenario_version
