# Traffic of one message type of one board, counted by rover_can_bus's can_manager.

string name           # from the manager's parameters, "unknown" for a type not listed
uint8 type
bool sent             # true: sent to the board, false: received from it
uint64 frames         # since start or reset
uint64 bytes          # data bytes
float32 rate          # frames/s
float32 last_age      # s since the newest one, -1: none yet
float32 longest_gap   # s between two of them
