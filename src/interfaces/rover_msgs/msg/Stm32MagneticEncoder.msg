# The magnetic encoder (AS5600) of one STM32 motor, inside Stm32MotorState. A count as the board sends it.

float64 count                   # angle in counts from the board's zero, 0 to range - 1; NaN: not sent or not read
float64 range                   # counts per turn, 4096; NaN: not sent
