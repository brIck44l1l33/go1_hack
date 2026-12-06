# Per-frame detections: original image stamp/frame; camera left/right/front.
# Aggregated unique list: camera=aggregate, ids sorted.
std_msgs/Header header
string camera
int32[] ids
