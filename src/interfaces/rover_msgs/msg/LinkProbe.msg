# One probe of the radio link. rover_comms' link_probe sends it, link_echo on the base returns it unchanged.

uint32 seq                      # one more per probe, from 0 when link_probe starts
int64 sent_ns                   # ns, the rover's monotonic clock at sending; only the rover reads it
