std_msgs/Header header
uint64 task_id
uint64 vision_token
uint8 task_type
uint8 pick_index
uint8 target_id
uint32 plan_attempt
uint8 stage
string name
ExecutionSegment[] segments
float64 planned_seconds
# Steady-clock durations from stage entry, -1 if event did not occur.
float64 sent_seconds
float64 accepted_seconds
float64 result_seconds
float64 elapsed_seconds
bool confirmed
