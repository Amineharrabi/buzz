# Something the pilot is asked to do. The pilot may refuse, and always decides itself how to stay safe.
uint8 LAUNCH=0
uint8 GO_TO=1              # goal in metres from the takeoff point: x along the nose at takeoff, y left, z up
uint8 GO_HOME=2
uint8 LAND=3
uint8 kind
float64[3] goal
