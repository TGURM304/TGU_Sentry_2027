# 有效图像的 header.stamp 为主机取到该帧时记录的 ROS 时间
# 系统时钟下映射 SDK 返回时刻，仿真时钟下使用当时的 ROS 时间
# 设备时间戳是独立计数，未映射为 ROS 时间，header.stamp 不是消息发布时间
# 失效空结果使用失效事件发布时的 ROS 时间
# header.frame_id 为相机机体坐标系 X 前 Y 左 Z 上
std_msgs/Header header
TrackedTarget[] targets
# true 表示该帧结合图像时刻的 IMU 姿态与相机外参进行旋转补偿
bool imu_compensated
# 选中的轨迹可处于短时丢失状态，使用 selected_observed 判断本帧是否实际观测
bool has_selected_target
uint64 selected_track_id
bool selected_observed
