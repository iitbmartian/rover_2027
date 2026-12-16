# What the CAN driver counted for one board since the driver started. Part of CanBusStats, which
# the driver of each bus publishes.

string name                     # the board, as in configs/can/boards.yaml
uint16 node_id                  # its node on the bus
uint64 rx_frames                # frames heard from the board
uint64 sent                     # frames written to the bus for the board
uint64 replaced                 # commands that a newer one of the same type took the place of
uint64 refused_wrong_node       # tx topic frames whose node_id is not the board's
uint64 refused_not_in_class     # tx topic frames of a type the board's class does not have
uint64 refused_wrong_length     # tx topic frames of the wrong length
uint64 refused_stopped          # frames for the board while it was stopped
uint64 refused_queue_full       # one-off events refused, the event queue was full or the bus lost
uint64 safe_frames              # safe frames the watchdog sent after a command went silent
uint64 heartbeats               # heartbeats the driver took in for the board
