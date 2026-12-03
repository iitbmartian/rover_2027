# Raw link base readings, published by rover_actuators on base_readings.

std_msgs/Header header  # when the kernel got the frame
uint16 quad_1           # counts of encoder 1, free running 16 bit counter
uint16 quad_2           # counts of encoder 2, the board wraps it at 5000
uint16 current          # raw current, 12 bit ADC
