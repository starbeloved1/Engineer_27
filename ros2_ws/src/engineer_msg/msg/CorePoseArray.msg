# 沿用图像采集时间；frame_id 表示当前数组的参考系。
std_msgs/Header header
# 至少存在一个有效核心时为 true
bool valid
string message
engineer_msg/CorePose[] cores
