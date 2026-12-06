# Joint order must exactly match the policy passport and SDK mapping.
# Accepted commands MUST pass the organiser fork's mandatory safety path.
std_msgs/Header header
string[12] joint_names
float32[12] q
float32[12] dq
float32[12] kp
float32[12] kd
float32[12] tau
