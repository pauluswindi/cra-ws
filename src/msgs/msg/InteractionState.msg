uint8 STATE_NONE=0
uint8 STATE_STATIC_CONTACT=1
uint8 STATE_RESISTIVE=2
uint8 STATE_ASSISTIVE=3

std_msgs/Header header
string[] name
uint8[] state
float64[] power_w  # W (tau_ext * filtered_vel)
