std_msgs/Header header
builtin_interfaces/Time cloud_stamp
string grid_id
uint16 layers
uint16 rows
uint16 cols
# uint8 in [layer, row, column, channel] order
uint8[] cells
bool pose_valid
float32 x
float32 y
float32 yaw
