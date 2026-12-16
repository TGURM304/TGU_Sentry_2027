# 上层模块的一次性空间相对角请求
# header 时间戳为请求参考时刻，frame_id 固定为 imu_reference
std_msgs/Header header
# yaw 绕参考系正 Z 向左为正，pitch 绕负 Y 向上为正，单位 rad
# 双轴均无效表示撤销上一云台请求及发射许可
bool yaw_valid
bool pitch_valid
float64 yaw_delta_rad
float64 pitch_delta_rad
# 参考时刻枪口在参考系中的姿态，供下位机对齐控制基准，单位 rad
bool reference_attitude_valid
float64 reference_yaw_rad
float64 reference_pitch_rad
# 上位机当前是否允许发射
bool fire_permitted
# 发射许可的截止时间 与 header 使用同一时钟 未设置或到期时禁止发射
builtin_interfaces/Time fire_expires_at
