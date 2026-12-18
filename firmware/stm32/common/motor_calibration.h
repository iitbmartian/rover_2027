/**
  * @file    motor_calibration.h
  * @brief   A board's calibration in integer counts: steering zero and inverts for the magnet, the
  *          rate and the encoders, and the current scale. No HAL.
  */
#ifndef FIRMWARE__STM32__COMMON__MOTOR_CALIBRATION_H_
#define FIRMWARE__STM32__COMMON__MOTOR_CALIBRATION_H_

#include <stdbool.h>
#include <stdint.h>

#define MAGNET_COUNTS_PER_REV 4096u

// AS5600 raw angle 0..4095 to counts from the zero, 0..4095: (raw - zero) mod 4096, and
// (-raw - zero) mod 4096 when the sensor is inverted, as the angle sent before this frame.
uint16_t magnet_counts(uint16_t raw, uint16_t zero, bool invert);
// A timer count, negated modulo 65536 when the encoder is inverted.
uint16_t encoder_counts(uint16_t count, bool invert);
// ADC counts to frame counts: (adc - offset) * scale / frame_scale rounded, clamped to +-127.
// -128 (unknown) while scale is 0.
int8_t current_counts(uint16_t adc, float offset, float scale, float frame_scale);
// A gyro reading in 1/16 deg/s, negated when inverted, clamped to +-32767 (-32768 is unknown).
int16_t rate_counts(int16_t gyro, bool invert);

#endif  // FIRMWARE__STM32__COMMON__MOTOR_CALIBRATION_H_
