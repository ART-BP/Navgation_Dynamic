# One observation at Gazebo simulation time, in the aligned navigation map.
std_msgs/Header header
uint32 id
# Changes on start and reset, including Gazebo resets without a clock jump.
uint64 episode
uint8 READY=0
uint8 CROSSING=1
uint8 FINISHED=2
uint8 phase
geometry_msgs/Pose pose
geometry_msgs/Vector3 velocity
float64 radius
