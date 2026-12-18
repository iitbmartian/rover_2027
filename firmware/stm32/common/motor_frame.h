/**
  * @file    motor_frame.h
  * @brief   The 8 byte motor sensor frame every STM32 board sends per motor (motor1_sensors,
  *          motor2_sensors): board time, limit switches, current, quadrature count, magnet angle
  *          and rate. No HAL: builds on a PC for the host tests.
  *
  * Layout (little endian):
  *   byte 0    bits 0..5 board time in ms modulo 64, bit 6 limit1, bit 7 limit2
  *   byte 1    current, int8, -128 unknown
  *   bytes 2,3 encoder count, uint16, wraps at 65536
  *   bytes 4,5 magnet angle, 0..4095, 0xFFFF unknown
  *   bytes 6,7 rate, int16 in 1/16 deg/s, -32768 unknown
  *
  * Example:
  *     MotorSample s = {37, false, true, 15, 40000, 1024, 458};
  *     uint8_t out[8];
  *     motor_frame_pack(&s, out);    // A5 0F 40 9C 00 04 CA 01
  */
#ifndef FIRMWARE__STM32__COMMON__MOTOR_FRAME_H_
#define FIRMWARE__STM32__COMMON__MOTOR_FRAME_H_

#include <stdbool.h>
#include <stdint.h>

#define MOTOR_FRAME_LENGTH 8
#define MOTOR_CURRENT_UNKNOWN ((int8_t)-128)
#define MOTOR_MAGNET_UNKNOWN ((uint16_t)0xFFFF)
#define MOTOR_RATE_UNKNOWN ((int16_t)-32768)

typedef struct
{
  uint8_t board_time;     // HAL_GetTick() at the sample; only the low 6 bits are sent
  bool limit1, limit2;    // end stops of direction 0 and 1, true: pressed
  int8_t current;         // A / frame scale, rounded, clamped to +-127; -128: unknown
  uint16_t encoder;       // timer count, sign by the invert bit, wraps at 65536
  uint16_t magnet;        // 0..4095 after zero and invert; 0xFFFF: unknown
  int16_t rate;           // 1/16 deg/s, sign as the magnet; -32768: unknown
} MotorSample;

// Writes the 8 bytes of a sample.
void motor_frame_pack(const MotorSample *sample, uint8_t out[MOTOR_FRAME_LENGTH]);
// Reads 8 bytes back into a sample (for tests). False for a null pointer.
bool motor_frame_unpack(const uint8_t in[MOTOR_FRAME_LENGTH], MotorSample *sample);

#endif  // FIRMWARE__STM32__COMMON__MOTOR_FRAME_H_
