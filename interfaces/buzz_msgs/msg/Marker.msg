# A marker of the dock in a camera picture. Pose in the drone's body frame: x along the nose, y left, z up.
float64 time_s             # of the picture, vehicle time
int32 id
float64[3] position
float64[4] attitude        # w x y z. The marker's x axis points out of its front, z up
