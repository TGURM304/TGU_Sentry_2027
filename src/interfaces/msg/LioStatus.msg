uint8 WAITING=0
uint8 MAPPING=1
uint8 DEGRADED=2
uint8 INVALID=3

std_msgs/Header header
uint8 state
bool odometry_valid
bool global_valid
uint32 keyframe_count
uint32 loop_count
uint32 pending_frames
string reason
