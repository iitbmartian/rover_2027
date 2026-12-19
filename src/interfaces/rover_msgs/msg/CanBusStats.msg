# Counts and timings of the CAN driver of one bus, published by can_bus at its stats_rate while the
# driver runs. The timings are microseconds and are the top of a power-of-two bucket: at most twice
# too high.

std_msgs/Header header
string bus                      # the CAN interface the driver runs on
bool connected                  # the bus is open
bool bus_off                    # the controller went bus-off
uint8 error_level               # of the driver's diagnostics: 0 ok, 1 warn, 2 error

uint64 received                 # frames read from the bus
uint64 sent                     # frames written to the bus
uint64 send_failed              # frames given up after retries
uint64 refused                  # frames refused: the tx topic checks, a stopped board, a full event queue
uint64 replaced                 # commands that a newer one of the same type took the place of
uint64 reconnects               # times the bus was opened again after it was lost
uint64 kernel_dropped           # frames the socket lost
uint64 adapter_lost             # frames the interface lost before the socket
uint64 error_frames             # bus error frames

uint32 rx_publish_us_p50        # time in the frame handler per received frame, 0 while rx_timing is off
uint32 rx_publish_us_p99
uint32 rx_publish_us_max
uint32 rx_gap_us_p99            # the wait from the end of one read of the bus to the start of the next, 0 while rx_timing is off
uint32 tx_latency_us_p50        # a tx topic message arriving to its frame written to the socket
uint32 tx_latency_us_p99
uint32 tx_latency_us_max
uint32 queue_wait_us_p99        # a frame waiting in the queue for the send thread

CanBoardStats[] boards          # one per board of the driver, in the order of the devices
