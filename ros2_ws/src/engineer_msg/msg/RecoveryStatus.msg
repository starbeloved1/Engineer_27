# Live control health, independent of the last task outcome.
std_msgs/Header header
uint8 NORMAL=0
uint8 WAITING=1
uint8 VERIFY_STOP=2
uint8 HARDWARE_LOCKED=3
uint8 state
bool start_pending
string message
# Bind readiness to the hardware input used to evaluate it.
bool ready
uint64 control_epoch
uint64 start_sequence
