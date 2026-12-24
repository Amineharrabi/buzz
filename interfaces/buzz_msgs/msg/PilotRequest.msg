# Something the pilot is asked to do. The pilot may refuse, and always decides itself how to stay safe.
uint8 LAUNCH=0
uint8 GO_TO=1              # goal in the frame of the position estimate, the same one the scans use
uint8 GO_HOME=2
uint8 LAND=3
uint8 RESUME=4             # cancel the way home. Refused if the drone has a reason of its own, such as the battery
uint8 HEARTBEAT=5          # the station is there and has nothing to ask
uint32 id                  # comes back in FlightStatus with the answer. 0 for none
uint8 kind
float64[3] goal
float64 yaw                # where to look at the goal, NaN if it does not matter
