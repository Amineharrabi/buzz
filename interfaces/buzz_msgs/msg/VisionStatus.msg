# Health of the visual odometry, sent for every estimate and at least 10 times per second.
float64 time_s             # vehicle time, seconds
string trust               # good, shaky or lost
bool feeding               # true while vision steers the autopilot
bool flow_works            # the flow sensor measures movement, so the drone can hold on without vision
float64 slid_m             # how far the position has slid away in all, before vision was cut off for that
int32 resets               # how often vision was lined up again after a loss
int32 restarts             # how often the estimator was started afresh
float64 brightness         # average of the left picture, 0 to 255
float64 latency_ms         # from taking the picture to having the position
int32 frames_dropped       # pictures the estimator had no time for
