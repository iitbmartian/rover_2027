/**
  * @file    motor_calibration.h
  * @brief   What a board still does to its readings in integer counts: the steering zero of its
  *          end limit, the current scale and the rate's unknown marker. ROS calibrates the rest.
  *          No HAL.
  */
#ifndef FIRMWARE__STM32__COMMON__MOTOR_CALIBRATION_H_
#define FIRMWARE__STM32__COMMON__MOTOR_CALIBRATION_H_

#include <stdbool.h>
#include <stdint.h>

#define MAGNET_COUNTS_PER_REV 4096u

// AS5600 raw angle 0..4095 to counts from the zero, 0..4095: (raw - zero) mod 4096, and
// (-raw - zero) mod 4096 when the sensor is inverted. Only the steering limit uses it.
uint16_t magnet_counts(uint16_t raw, uint16_t zero, bool invert);
// ADC counts to frame counts: (adc - offset) * scale / frame_scale rounded, clamped to +-127.
// -128 (unknown) while scale is 0.
int8_t current_counts(uint16_t adc, float offset, float scale, float frame_scale);
// A gyro reading in 1/16 deg/s as read; -32768, which means unknown, becomes -32767.
int16_t rate_counts(int16_t gyro);

#endif  // FIRMWARE__STM32__COMMON__MOTOR_CALIBRATION_H_
