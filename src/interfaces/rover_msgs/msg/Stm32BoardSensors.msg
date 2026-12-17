# The values of an STM32 board that belong to no motor, inside Stm32BoardState.
# An integer the board does not send is -1.

builtin_interfaces/Time stamp   # of the newest check reply; zero: never
int32 magnetic_encoder_status   # AS5600 STATUS register (bit 5: magnet seen), -1: not reported
int32 imu_status                # BNO055 SYS_STATUS (5: fusion running), -1: not reported
int8 imu_ok                     # 1: the BNO055 answers and runs, 0: it does not, -1: not reported
int64 i2c_errors                # I2C faults that needed a recovery, -1: not reported
