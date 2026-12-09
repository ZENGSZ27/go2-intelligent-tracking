# One suspected fall episode from a tracked human pose.
std_msgs/Header header
int64 track_id
# Camera pixel bounds in [x_min, y_min, x_max, y_max] order.
float32[4] bbox
# YOLO person detection confidence.
float32 detection_confidence
