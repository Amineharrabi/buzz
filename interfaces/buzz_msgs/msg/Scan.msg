# A depth picture worth sending to the station. Becomes buzz.link.Scan in interfaces/link.proto, which explains the pixels.
uint32 seq
float64 time_s
float64[3] position
float64[4] attitude        # w, x, y, z
float32 drift_m            # how far the position may have drifted since the previous scan
float64[3] own_map         # the same position on the drone's own map, which it corrects with what it sees
uint8[] depth
uint16 width               # of the depth picture
uint8[] warm               # which of its pixels are warmer than what is around them. Empty as a rule
