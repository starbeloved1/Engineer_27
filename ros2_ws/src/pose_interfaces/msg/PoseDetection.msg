uint8 PILLAR=0
uint8 EXCHANGE=1
uint8 class_id
float64 confidence
# 原图像素 xyxy。
float64[4] bbox
# 固定点序：TL TR BL BR ring light_BR light_TR shell_R shell_M shell_L light_TL light_BL。
# pillar 使用前 5 点；exchange 使用后 7 点。PnP 暂不使用 ring。
pose_interfaces/Keypoint2D[12] keypoints
