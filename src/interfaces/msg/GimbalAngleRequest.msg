# 云台控制模式常量
uint8 MODE_HOLD=0
uint8 MODE_TRACK=1
uint8 MODE_SEARCH=2
uint8 MODE_TURN=3

# 上层模块统一云台控制请求
# header 时间戳为请求参考时刻，frame_id 固定为 imu_reference
std_msgs/Header header
# 请求模式，区分保持、目标跟踪、无目标搜索和指定方向转向
uint8 mode
# TURN 模式有效，true 表示相对当前大 Yaw 航向转向，false 表示转向 imu_reference 绝对航向
bool turn_relative
# yaw 绕参考系正 Z 向左为正，pitch 绕负 Y 向上为正，单位 rad
# TRACK 模式下为相对参考时刻误差角，TURN 模式下为目标转向角
bool yaw_valid
bool pitch_valid
float64 yaw_delta_rad
float64 pitch_delta_rad
# 参考时刻枪口在参考系中的姿态，供对齐与诊断使用，单位 rad
bool reference_attitude_valid
float64 reference_yaw_rad
float64 reference_pitch_rad
# 上位机当前是否允许发射，仅 TRACK 模式生效
bool fire_permitted
# 发射许可的截止时间，与 header 使用同一时钟，未设置或到期时禁止发射
builtin_interfaces/Time fire_expires_at
