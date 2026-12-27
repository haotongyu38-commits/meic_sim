std_msgs/Header header
uint8 IDLE=0
uint8 RUNNING=1
uint8 SUCCEEDED=2
uint8 FAILED=3
bool ready
bool estop
bool holding
uint8 status
uint32 task_id
# Match time in seconds. -1 means unavailable.
int32 remaining_s
uint8 action_flag
uint8 status_bits
uint16 ack_seq
uint16 fault_code
