# One CAN frame, as received from the bus or to be sent on it. Published by rover_can_bus on can/rx/<device>,
# and by whoever commands a board on can/tx. The bus id is node_id and type, packed by the driver.

std_msgs/Header header  # received frames: the time the kernel got the frame
uint8 node_id           # board on the bus
uint8 type              # message type of that board
uint8 length            # bytes of data used, 0 to 8
uint8[8] data           # unused bytes are zero
