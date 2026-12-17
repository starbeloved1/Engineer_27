std_msgs/Header header
# One source per producer. Unobserved rates and ages are -1.
string source
string[] streams
float64[] hz
float64[] age_seconds
bool ready
uint64 tf_failures
string reason
