# 保留图像采集时间和相机光学 frame_id。
std_msgs/Header header
uint32 image_width
uint32 image_height
# valid=true 表示本帧推理正常，允许 detections 为空；false 表示异常或过期。
bool valid
string message
float64 processing_ms
pose_interfaces/PoseDetection[] detections
