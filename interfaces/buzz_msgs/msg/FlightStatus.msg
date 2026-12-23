# What the onboard layer is doing. Positions are ENU metres in the takeoff frame.
float64 time_s             # vehicle time, seconds
string behaviour           # for example "hover"
string phase               # behaviour-specific phase name
string reason              # why the behaviour aborted, empty otherwise
float64[3] position
float64[3] target
bool estimate_valid
bool armed
