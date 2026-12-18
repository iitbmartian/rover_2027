/**
  * @file    motor_command.h
  * @brief   The bytes a board is sent: the motors frame and the heartbeat request. No HAL.
  *
  * Example:
  *     int16_t drive, steer;
  *     uint8_t sequence;
  *     if (motor_command_unpack(data, dlc, 1000, &drive, &steer, &sequence)) { ... }
  */
#ifndef FIRMWARE__STM32__COMMON__MOTOR_COMMAND_H_
#define FIRMWARE__STM32__COMMON__MOTOR_COMMAND_H_

#include <stdbool.h>
#include <stdint.h>

#define MOTOR_COMMAND_LENGTH 5
#define HEARTBEAT_REQUEST_LENGTH 2

// Drive (int16 LE), steer (int16 LE), sequence. False for another length or a duty beyond
// +-raw_max: the frame is then ignored.
bool motor_command_unpack(
  const uint8_t *data, uint8_t length, int16_t raw_max, int16_t *drive,
  int16_t *steer, uint8_t *sequence);
// The sum of the two request bytes. False for a shorter frame.
bool heartbeat_request_sum(const uint8_t *data, uint8_t length, uint16_t *sum);

#endif  // FIRMWARE__STM32__COMMON__MOTOR_COMMAND_H_
