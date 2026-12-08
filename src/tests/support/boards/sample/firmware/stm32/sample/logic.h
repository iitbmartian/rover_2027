// Messages and safety of the sample board. No chip calls: time and bytes come from the caller.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "config.h"

typedef struct
{
  double speed;          // what the motor is given
  uint32_t commanded_ms;
  uint8_t reply[STATUS_LENGTH];
  bool reply_waiting;
} Board;

bool decode_drive(const uint8_t * data, uint32_t length, double * speed);
bool decode_ping(const uint8_t * data, uint32_t length, uint16_t * token);
void encode_status(uint16_t token, uint8_t * data);

void board_logic_start(Board * board);
void board_logic_message(
  Board * board, uint8_t type, const uint8_t * data, uint32_t length, uint32_t now_ms);
void board_logic_tick(Board * board, uint32_t now_ms);
