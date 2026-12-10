# 管理结果的发布时间和底盘速度参考坐标系 base_link
std_msgs/Header header
uint64 session_id
bool chassis_valid
builtin_interfaces/Time chassis_expires_at
geometry_msgs/Twist chassis_velocity
# 云台请求种类，机械位置仅供关节调试，空间相对角不映射为机械角
uint8 GIMBAL_NONE=0
uint8 GIMBAL_RELATIVE_ANGLE=1
uint8 GIMBAL_JOINT_POSITION=2
uint8 gimbal_kind
# 原请求参考时刻及坐标系，重复发布保留同一参考，不累加相对角
builtin_interfaces/Time gimbal_reference_time
string gimbal_reference_frame_id
builtin_interfaces/Time gimbal_expires_at
# 相对瞄准方向角，yaw 绕 base_link 正 Z，pitch 绕负 Y，单位 rad
bool yaw_valid
bool pitch_valid
float64 yaw_delta_rad
float64 pitch_delta_rad
# 机械关节目标角，bit 0 到 2 分别为大 Yaw、小 Yaw、Pitch，相对各自父关节，单位 rad
uint8 gimbal_joint_valid_axes
float64[3] gimbal_joint_target_angle_rad
