# Predicted occupancy. Predictions never authorize motion. window_end < 0 means "stays".
builtin_interfaces/Time stamp
string mission
uint64 version
string planner
string[] robots
string[] window_robots
string[] window_vertices
float64[] window_begins
float64[] window_ends
string[] progress        # last confirmed vertex of each robot
string phase
