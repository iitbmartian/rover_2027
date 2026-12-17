# The CAN bus as rover_can_bus's can_manager sees it.

std_msgs/Header header
bool connected                  # the manager is listening on the interface
string bus_state                # ok, error warning, error passive, bus off or not connected
float32 bus_load                # 0 to 1, estimated from the frames
uint64 frames                   # all frames seen, since start or reset
uint64 bytes                    # data bytes
uint64 unknown_ids              # frames of a node that is no listed board
uint16[] unknown_can_ids        # the first different ids of those
uint64 other_frames             # extended and remote frames
uint64 error_frames
uint64 kernel_dropped           # frames the manager's own socket lost

bool driver_alive               # the driver's diagnostics are arriving
string driver_status            # its diagnostics message
uint64 driver_kernel_dropped
uint64 driver_send_failed
uint64 driver_refused
uint64 adapter_lost             # frames the interface lost before any socket

BoardHealth[] boards
