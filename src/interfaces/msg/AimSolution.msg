# 图像时刻的目标观测，时间语义与 tracked 相同
# frame_id 为枪口安装轴系，X 前 Y 左 Z 上，无需在 URDF 中发布此坐标系
std_msgs/Header header
bool valid
uint64 track_id
# 仅对该帧实际观测到的选中目标输出有效角度
float64 observation_yaw_rad
float64 observation_pitch_rad
# 目标在 Pitch 机械坐标系中的位置，原点为 Pitch 关节原点，单位 m
string position_frame_id
geometry_msgs/Point position_pitch
# 弹道只在图像时刻 IMU 姿态可用且低弹道有解时有效
# 参考系由 IMU 四元数确定，要求其 Z 轴指向重力反方向
bool ballistic_valid
string ballistic_reference_frame_id
float64 ballistic_yaw_rad
float64 ballistic_pitch_rad
float64 flight_time_s
# 当前使用的配置初速，单位 m/s，尚未接入测速反馈
float64 projectile_speed_mps
