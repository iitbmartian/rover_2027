# The quadrature encoder of one STM32 motor, inside Stm32MotorState. A count as the board sends it.

float64 count                   # quadrature count, 0 to range - 1; NaN: not sent
float64 range                   # the count wraps at this value, 65536; NaN: not sent
