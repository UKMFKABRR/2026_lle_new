# One measured quantity of an EPOS4 axis (position, velocity or current).
std_msgs/Header header
float64 tar   # target value (e.g. commanded target position)
float64 des   # demand value from the EPOS4 trajectory generator / current loop
float64 act   # actual (measured) value
