# 人工或上层模块的一次性空间方向变化请求
# header.stamp 为请求的参考时刻，frame_id 为该时刻的大 Yaw 坐标系 base_link
# 与相机系视觉观测偏差、机械关节角和 IMU 惯性姿态角分别表达不同物理量
std_msgs/Header header
# 从参考时刻的瞄准方向起算，不能在每个处理周期重复累加
# yaw 绕 base_link 正 Z 向左为正，pitch 绕负 Y 向上为正，单位 rad
bool yaw_valid
bool pitch_valid
float64 yaw_delta_rad
float64 pitch_delta_rad
