# Health and traffic of one board on the CAN bus, judged from its frames. Health is only reported,
# nothing acts on it. The heartbeat of the board is BoardHeartbeat on hw/<board>/health.

uint8 UNKNOWN=0     # not judged yet
uint8 HEALTHY=1
uint8 LOST=3        # no frames (2 is not used)
uint8 STOPPED=4     # stopped by command

string name
uint8 node_id
uint8 state
string reason
builtin_interfaces/Time since   # when state last changed

uint64 rx_frames                # from the board, since start or reset
uint64 rx_bytes                 # data bytes
uint64 tx_frames                # to the board
uint64 tx_bytes
float32 rx_rate                 # frames/s
float32 tx_rate
float32 last_age                # s since the newest frame from the board, -1: none yet
float32 longest_gap             # s between two frames from the board
uint64 unknown_types            # frames of a type not listed for the board
uint64 wrong_lengths
CanTypeStats[] types
string decoder                  # what the board's own nodes say in diagnostics, empty: nothing recent
