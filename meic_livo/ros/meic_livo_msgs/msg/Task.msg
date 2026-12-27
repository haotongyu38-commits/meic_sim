std_msgs/Header header
uint8 WAIT=0
uint8 ACQUIRE=1
uint8 BUILD=2
uint8 INSPECT=3
uint8 STANDBY=0
uint8 NAV=1
uint8 LOCAL=2
uint8 mode
uint8 action
uint16 target
# Nonzero for a local action. NAV uses zero. STANDBY requests a stop.
uint32 task_id
