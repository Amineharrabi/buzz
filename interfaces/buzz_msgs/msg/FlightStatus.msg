# What the onboard pilot is doing. Positions are ENU metres in the drone's own frame, which starts at takeoff.
float64 time_s             # vehicle time, seconds
string phase               # see NavPhase in onboard/buzz_core/include/buzz/navigator.hpp
string goal_result         # none, active, reached, unreachable or interrupted
string trust               # how far the position can be believed: good, shaky or lost
string reason              # why the pilot gave up on what it was asked to do, empty otherwise
float64[3] position
float64[3] target
float64 yaw
float64 lamp               # 0 to 1
float64 planning_ms        # time the last path search took
float64 avoid_ms           # time from depth picture to updated command
bool estimate_valid
bool armed
