std_msgs/Header header
uint64 token
bool valid
geometry_msgs/Pose station_pose
float64 radius
# 初始画面上方为 0，顺时针编号。observed 为融合窗口内直接匹配过的矿位。
geometry_msgs/Pose[6] poses
bool[6] observed
uint8 observation_count
float64 fitting_error
uint16 samples
