# motion_control 统一输出的发布时间，frame_id 固定为 base_link
std_msgs/Header header
# host_comm 当前连接会话，0 表示没有有效连接
uint64 session_id
# 底盘速度在 base_link 表达，X 向前 Y 向左，绕正 Z 左转，单位 m/s 与 rad/s
bool chassis_valid
builtin_interfaces/Time chassis_expires_at
geometry_msgs/Twist chassis_velocity
# 云台三轴独立惯性目标，坐标系固定为 imu_reference，单位 rad 与 rad/s
# 三轴均无效时清除上一云台请求及发射许可
builtin_interfaces/Time gimbal_expires_at
uint8 gimbal_mode
bool big_yaw_valid
bool small_yaw_valid
bool pitch_valid
float64 big_yaw_target_rad
float64 big_yaw_vel_ff_radps
float64 small_yaw_target_rad
float64 small_yaw_vel_ff_radps
float64 pitch_target_rad
float64 pitch_vel_ff_radps
bool fire_permitted
builtin_interfaces/Time fire_expires_at
