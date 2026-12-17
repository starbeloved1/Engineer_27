uint32 id
float64 angle_deg
uint32 ik_index
uint32 path_index
float64 pregrasp_cost
float64 tail_cost
float64 cost
# Planned arm motion plus non-overlapping gripper time.
float64 motion_seconds
float64 max_step_deg
# Pregrasp only, joint order follows PickDiagnostics.joint_names.
float64[] joint_travel_rad
float64 tcp_distance
float64 tcp_length
float64 detour_ratio
