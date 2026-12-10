# motion_control 统一输出的发布时间，frame_id 固定为 base_link
std_msgs/Header header
# host_comm 当前连接会话，0 表示没有有效连接
uint64 session_id
# 底盘速度在 base_link 表达，X 向前 Y 向左，绕正 Z 左转
# 线速度单位 m/s，角速度单位 rad/s，到期后不得继续使用
bool chassis_valid
builtin_interfaces/Time chassis_expires_at
geometry_msgs/Twist chassis_velocity
# 云台请求保持原参考时刻的空间相对角语义
# 该请求不是机械关节目标角，也不是下位机 IMU 闭环的姿态设定值
bool gimbal_valid
# 原请求参考时刻及 base_link 坐标系，重复发布不累加相对角
builtin_interfaces/Time gimbal_reference_time
string gimbal_reference_frame_id
builtin_interfaces/Time gimbal_expires_at
# yaw 绕参考时刻的 base_link 正 Z 向左为正
# pitch 绕参考时刻的 base_link 负 Y 向上为正，单位 rad
bool yaw_valid
bool pitch_valid
float64 yaw_delta_rad
float64 pitch_delta_rad
