# Where the operator is and has walked, as the station sees it. ENU metres in the drone's own frame, the same one the scans use.
float64 time_s             # when it was true, vehicle time
float64[3] position        # of the empty dock: the centre of a drone that sits in it
float64 yaw                # the way the chest faces
float64[3] velocity
float64 sigma_m            # how far off the position may be, typically
bool standing              # has stood still for a while
uint32 first_step          # the number of the first of the steps
float64[] steps            # places the operator has walked through, x y z after each other, oldest first
