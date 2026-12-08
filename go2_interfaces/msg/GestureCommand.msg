# Recognized hand-gesture command with dwell/hold hysteresis metadata.
std_msgs/Header header

string gesture_name

uint8 GESTURE_NONE=0
uint8 GESTURE_START_RESUME=1
uint8 GESTURE_PAUSE=2
uint8 GESTURE_STOP=3
uint8 GESTURE_POINT_SELECT=4
uint8 gesture_code

int32 finger_count
float32 confidence
float32 hold_duration
bool triggered
float32 point_x_norm
float32 point_y_norm
