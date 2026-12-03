# Raw wrist readings, published by rover_actuation on wrist_readings.

std_msgs/Header header  # when the kernel got the frame
uint16 quad_1           # counts of motor 1, free running 16 bit counter
uint16 quad_2           # counts of motor 2
uint16 current_1        # raw current of motor 1, 12 bit ADC
uint16 current_2
