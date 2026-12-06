uint8 STATE_DETECTING=0
uint8 STATE_TRACKING=1
uint8 STATE_TEMPORARILY_LOST=2

uint64 track_id
uint8 state
# false 表示本帧没有观测，位置为滤波器预测值
bool observed
float32 observation_age_ms
string label
string color
uint8 armor_type
# 位置和速度采用当前相机机体坐标系，姿态补偿状态由 TrackedTargetArray 标明
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
