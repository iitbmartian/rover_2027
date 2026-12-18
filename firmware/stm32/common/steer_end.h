/**
  * @file    steer_end.h
  * @brief   The steering end stop of a board: where "straight" is, and the steer_end message by
  *          which ROS changes it. No HAL: builds on a PC for the host tests.
  *
  * The message (little endian): zero uint16 (0xFFFF: the built in zero and direction), invert
  * uint8 0 or 1, enabled uint8 0 or 1. Until one arrives the stop is on, with the built in zero.
  *
  * Example:
  *     SteerEnd end;
  *     steer_end_init(&end, STEER_ZERO_COUNTS, INVERT_STEER_SENSOR);
  *     if (steer_end_hit(&end, magnet_raw, steer, limit_counts)) steer = 0;
  */
#ifndef FIRMWARE__STM32__COMMON__STEER_END_H_
#define FIRMWARE__STM32__COMMON__STEER_END_H_

#include <stdbool.h>
#include <stdint.h>

#define STEER_END_MESSAGE_LENGTH 4
#define STEER_END_BUILT_IN ((uint16_t)0xFFFF)

typedef struct
{
  uint16_t zero;        // counts with the wheel straight
  bool invert;          // the magnet counts down for a positive command
  bool enabled;
  uint16_t built_zero;  // of the board's header
  bool built_invert;
} SteerEnd;

void steer_end_init(SteerEnd *end, uint16_t zero, bool invert);
// Takes the message. False, changing nothing, for a short frame or a value that cannot be.
bool steer_end_take(SteerEnd *end, const uint8_t *data, uint8_t length);
// True when the command `steer` (its sign) would take the wheel further past `limit` counts.
bool steer_end_hit(const SteerEnd *end, uint16_t magnet_raw, int16_t steer, int16_t limit);

#endif  // FIRMWARE__STM32__COMMON__STEER_END_H_
