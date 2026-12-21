int32 id
string mode            # idle | to_pickup | to_dropoff | to_dock | charging | dead
float32 battery        # percent
geometry_msgs/Pose2D pose_estimate   # EKF estimate (map frame, metres)
geometry_msgs/Pose2D pose_truth      # simulation ground truth
int32 order_id         # -1 when none
int32 distance_cells
float32 tracking_error_mean_m
float32 localization_error_mean_m
