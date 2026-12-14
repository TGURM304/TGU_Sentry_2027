# 图像时刻的目标观测，时间语义与 tracked 相同
# frame_id 为枪口安装轴系，X 前 Y 左 Z 上，无需在 URDF 中发布此坐标系
std_msgs/Header header
# 本帧实际观测到选中目标且解算成功
bool valid
uint64 track_id
# 仅对该帧实际观测到的选中目标，观测角才表示本帧观测
float64 observation_yaw_rad
float64 observation_pitch_rad
# 目标在 Pitch 机械坐标系中的位置，原点为 Pitch 关节原点，单位 m
string position_frame_id
geometry_msgs/Point position_pitch
# 提前量按整车中心匀速和 yaw 匀角速度预测所选装甲板
# 预测时长包含图像年龄和弹丸飞行时间
# 未补偿预测期间相机原点的平移
# lead 角在枪口轴系表达，predicted_position_pitch 为预计命中时目标位置
bool lead_valid
float64 lead_yaw_rad
float64 lead_pitch_rad
geometry_msgs/Point predicted_position_pitch
float64 prediction_horizon_s
# 弹道角针对预测位置求解，在 pitch 机械坐标系中以负 Z 为重力方向
# 弹道与提前量由弹速、目标估计和弹道模型计算，不依赖 IMU
bool ballistic_valid
string ballistic_reference_frame_id
float64 ballistic_yaw_rad
float64 ballistic_pitch_rad
float64 flight_time_s
# 相对预测落点方向的抬角补偿，单位 rad
float64 ballistic_pitch_offset_rad
# 当前使用的配置初速，单位 m/s，尚未接入测速反馈
float64 projectile_speed_mps
