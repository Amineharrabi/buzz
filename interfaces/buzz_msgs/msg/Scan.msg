# A depth picture worth sending to the station. Becomes buzz.link.Scan in interfaces/link.proto, which explains the pixels.
uint32 seq
float64 time_s
float64[3] position
float64[4] attitude        # w, x, y, z
uint8[] depth
