# Marker identity and dictionary used for decoding.
int32 id
string dictionary

# Physical length of one black outer edge, in metres.
float64 marker_size

# Pixel coordinates in the input image. Corner order is:
# top-left, top-right, bottom-right, bottom-left.
geometry_msgs/Point center
geometry_msgs/Point[4] corners

# Marker pose in the camera optical frame. The pose is only meaningful when
# pose_valid is true.
bool pose_valid
geometry_msgs/Pose pose
float64 reprojection_error
