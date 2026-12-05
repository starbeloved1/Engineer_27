uint8 IDLE=0
uint8 PLANNING=1
uint8 READY=2
uint8 EXECUTING=3
uint8 WAITING_NEXT=4
uint8 SUCCEEDED=5
uint8 FAILED=6
uint8 CANCELED=7

uint8 TASK_NONE=0
uint8 TASK_PICK=1
uint8 TASK_PLACE=2

std_msgs/Header header
uint64 task_id
# 任务类型独立于串口 mode；阶段为当前任务内的编号。
uint8 task_type
uint8 stage
uint8 phase
string execution_mode
bool target_valid
bool gripper_known
bool gripper_closed
bool object_attached
string message
