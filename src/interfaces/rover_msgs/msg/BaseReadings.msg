# Raw link base readings, published by rover_sensors on base_readings.

std_msgs/Header header  # when the kernel got the frame
uint16 quad_1           # counts of encoder 1, free running 16 bit counter
uint16 quad_2           # unused, 0: the board has one encoder since its one motor firmware
uint16 current          # raw current, 12 bit ADC
