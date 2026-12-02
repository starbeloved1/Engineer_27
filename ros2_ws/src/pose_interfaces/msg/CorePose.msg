# 仅本帧候选序号，不能视为持久 ID；相机系和转换结果保留相同序号。
uint32 candidate_index
# 仅 valid=true 时 pose 和质量指标可供业务使用。
bool valid
# 核心自身原点，位置 m，朝向单位四元数 xyzw；参考系在外层 header。
geometry_msgs/Pose pose
# bit0..11 对应模型 12 点顺序，ring 的 bit4 不使用。
uint16 visible_mask
uint16 point_count
uint16 inlier_count
float64 reprojection_rmse
string message
