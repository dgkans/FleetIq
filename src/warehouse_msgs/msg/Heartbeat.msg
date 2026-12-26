# Occupancy evidence. `stamp` is when the pose was measured, not when it was sent.
uint8 OUTSIDE=0
uint8 INSIDE=1
uint8 UNCERTAIN=2
builtin_interfaces/Time stamp
string robot
uint8 occupancy
float64 x
float64 y
float64 yaw
float64 position_sigma
bool idle
