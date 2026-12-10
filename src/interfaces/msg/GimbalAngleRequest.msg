# 参考时刻和参考坐标系，frame_id 固定为当时的大 Yaw 坐标系 base_link
std_msgs/Header header
# 从参考时刻的瞄准方向起算的一次性角位移，不是机械关节位置
# yaw 绕 base_link 的正 Z 轴向左为正，pitch 绕负 Y 轴向上为正，单位 rad
bool yaw_valid
bool pitch_valid
float64 yaw_delta_rad
float64 pitch_delta_rad
