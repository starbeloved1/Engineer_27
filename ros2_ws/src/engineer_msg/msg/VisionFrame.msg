# 与公开 PoseArray 同源。token=0 表示实时检测，非零表示锁框后处理的帧。
uint64 token
bool ready
geometry_msgs/PoseArray targets
# 取矿与 targets.poses 逐项对应，保留原始检测框下标。仅在同一锁框 token 内稳定。兑矿留空。
uint32[] roi_ids
