# Independent safety supervisor status governing /cmd_vel arbitration.
std_msgs/Header header

bool estop_active
# Changes on each engage and remains published after release, so missed edges
# cannot silently preserve an upstream tracking lock. Reset also signals restart.
uint64 estop_generation
bool safe_to_move

uint8 RISK_NORMAL=0
uint8 RISK_SLOWDOWN=1
uint8 RISK_STOP=2
uint8 RISK_ESTOP=3
uint8 risk_level

float32 min_obstacle_distance
float32 speed_scale
bool cmd_timeout
bool sensor_timeout
bool lidar_fusion_fallback
string active_reason
