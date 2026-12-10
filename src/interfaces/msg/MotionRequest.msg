# 管理结果的发布时间和底盘速度参考坐标系 base_link
std_msgs/Header header
uint64 session_id
bool chassis_valid
builtin_interfaces/Time chassis_expires_at
geometry_msgs/Twist chassis_velocity
# 云台请求表达参考时刻的空间相对角
bool gimbal_valid
# 原请求参考时刻及坐标系，重复发布保留同一参考，不累加相对角
builtin_interfaces/Time gimbal_reference_time
string gimbal_reference_frame_id
builtin_interfaces/Time gimbal_expires_at
# 相对瞄准方向角，yaw 绕 base_link 正 Z，pitch 绕负 Y，单位 rad
bool yaw_valid
bool pitch_valid
float64 yaw_delta_rad
float64 pitch_delta_rad
