# 串口反馈状态帧
std_msgs/Header header
uint8 UNKNOWN=0
uint8 MANUAL=1
uint8 PICK=2
uint8 PLACE=3
bool use_mock_hardware
bool feedback_valid
bool faulted
bool tx_enabled
uint8 mode
# Binary GRIP feedback: 0 open, 1 closed. See gripper_state for arrival.
uint8 gripper_position
uint8 gripper_state
uint64 control_epoch
uint64 rx_frames
uint64 tx_frames
uint64 rejected_frames
string error

uint8 STORAGE_IDLE=0
uint8 STORING=1
uint8 STORED=2
uint8 STORAGE_FAILED=3
uint8 STORAGE_CANCELED=4
uint64 storage_task_id
uint64 storage_session
uint8 storage_round
uint8 storage_state
# 交接轮次，0 空闲或清零，1/2 表示两次存矿。
uint8 pick_done
uint8 store_done
# RX[30] 原始电平。上升沿计数由驱动逐帧生成，避免状态降频漏掉短脉冲。
uint8 start
uint64 start_sequence
