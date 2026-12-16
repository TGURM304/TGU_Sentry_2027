# motion_control 统一输出的发布时间，frame_id 固定为 base_link
std_msgs/Header header
# host_comm 当前连接会话，0 表示没有有效连接
uint64 session_id
# 底盘速度在 base_link 表达，X 向前 Y 向左，绕正 Z 左转，单位 m/s 与 rad/s
bool chassis_valid
builtin_interfaces/Time chassis_expires_at
geometry_msgs/Twist chassis_velocity
# 云台请求，双轴均无效时清除上一云台请求及发射许可
# gimbal 的时间戳为原请求参考时刻，坐标系固定为 imu_reference
builtin_interfaces/Time gimbal_expires_at
GimbalAngleRequest gimbal
