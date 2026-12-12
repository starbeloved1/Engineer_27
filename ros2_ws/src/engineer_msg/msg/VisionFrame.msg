# 与公开 PoseArray 同源。token=0 表示实时检测，非零表示锁框后处理的帧。
uint64 token
bool ready
geometry_msgs/PoseArray targets
