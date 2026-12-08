# Tracked visual/fused target state in camera and base_footprint coordinates.
std_msgs/Header header

int32 target_id
string class_name
float32 confidence

# Bounding box in image pixel coordinates [x1, y1, x2, y2]
float32[4] bbox
float32 center_x
float32 center_y

# Polar and Cartesian target state in base_footprint (+bearing is left/CCW)
float32 distance
float32 bearing
geometry_msgs/Vector3 velocity
geometry_msgs/Point position_3d
bool distance_valid

uint8 STATUS_NONE=0
uint8 STATUS_TRACKING=1
uint8 STATUS_OCCLUDED=2
uint8 STATUS_LOST=3
uint8 tracking_status

float32 reid_similarity
