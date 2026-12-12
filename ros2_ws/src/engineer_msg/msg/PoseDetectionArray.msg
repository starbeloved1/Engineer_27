std_msgs/Header header
uint32 image_width
uint32 image_height
# true 表示本帧推理正常且允许 detections 为空，false 表示异常或过期
bool valid
string message
float64 processing_ms # 模块处理耗时
engineer_msg/PoseDetection[] detections

uint64 token
