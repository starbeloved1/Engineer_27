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
uint8 TASK_EXCHANGE=3

std_msgs/Header header
uint64 task_id
uint8 task_type
uint8 stage
uint8 phase
string execution_mode
bool target_valid
bool gripper_known
bool gripper_closed
bool object_attached
string message

uint8 WAITING_TARGET=8
uint8 SAMPLING=9
bool automatic
uint8 required_mode
uint8 hardware_mode
bool vision_ready
uint16 samples
uint16 samples_required

uint8 WAITING_STORAGE=10
bool multi_target
uint8 pick_index
uint8 pick_total
uint8 target_id
uint64 vision_token # 本任务锁框代次，解锁后保留至下一任务
