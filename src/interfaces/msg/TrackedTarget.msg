uint8 STATE_DETECTING=0
uint8 STATE_TRACKING=1
uint8 STATE_TEMPORARILY_LOST=2

uint64 track_id
uint8 state
# false 表示本帧没有实际观测，位置为轨迹预测值
bool observed
# 当前帧主机收帧时刻距离最近一次实际观测的时间，单位 ms
float32 observation_age_ms
string label
string color
uint8 armor_type
# 目标中心位于当前相机机体坐标系 X 前 Y 左 Z 上，单位 m
geometry_msgs/Point position
# 当前相机轴表达的目标相对运动速度，单位 m/s，包含相机自身平移的影响
# 图像时刻 IMU 姿态与固定外参用于旋转补偿，机器人自身平移仍影响此速度
geometry_msgs/Vector3 velocity
