std_msgs/Header header
TrackedTarget[] targets
# true 表示位置和速度已结合图像时刻的 IMU 姿态与相机外参
bool imu_compensated
bool has_selected_target
uint64 selected_track_id
bool selected_observed
