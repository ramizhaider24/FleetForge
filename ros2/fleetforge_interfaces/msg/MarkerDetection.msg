std_msgs/Header header
int32 marker_id
string station_type    # pickup | dropoff | dock | unknown
geometry_msgs/Pose pose # marker pose in the camera optical frame
float32 confidence     # heuristic score (not calibrated)
float32 reprojection_error_px
