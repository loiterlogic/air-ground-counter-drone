uint8 INVALID=0
uint8 CAM_ONLY=1
uint8 LIDAR_ONLY=2
uint8 FULL=3

std_msgs/Header header
uint8 mode
bool cam_valid
bool lidar_valid
float64 cam_age_s
float64 lidar_age_s
