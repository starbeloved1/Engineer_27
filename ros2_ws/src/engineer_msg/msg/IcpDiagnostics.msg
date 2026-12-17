std_msgs/Header header
uint64 token
uint32 detections
uint32 workers
IcpRoiDiagnostics[] rois
float64 conversion_ms
float64 projection_ms
float64 layout_ms
float64 frame_ms
string reason
string detail
# Zero required samples means single-target ICP. Layout distances in metres.
uint16 samples_required
uint16 samples
bool layout_fitted
bool[6] observed
float64 radius
float64 fitting_error
float64 max_axis_deg

# Frame and fused layout in the base frame, before and after position weighting.
string layout_frame
float64 observed_position_weight
geometry_msgs/Pose[] raw_poses
LayoutObservation[] frame_slots
LayoutObservation[] fused_slots
