#include "logic.h"

#include <string.h>

static uint16_t word(const uint8_t * data) {return (uint16_t)(data[0] | (data[1] << 8));}

bool decode_drive(const uint8_t * data, uint32_t length, double * speed)
{
  if (length != DRIVE_LENGTH) {
    return false;
  }
  *speed = (int16_t)word(data) * DRIVE_SPEED_SCALE;
  return true;
}

bool decode_ping(const uint8_t * data, uint32_t length, uint16_t * token)
{
  if (length != PING_LENGTH) {
    return false;
  }
  *token = word(data);
  return true;
}

void encode_status(uint16_t token, uint8_t * data)
{
  data[0] = (uint8_t)token;
  data[1] = (uint8_t)(token >> 8);
}

void board_logic_start(Board * board) {memset(board, 0, sizeof *board);}

void board_logic_message(
  Board * board, uint8_t type, const uint8_t * data, uint32_t length, uint32_t now_ms)
{
  uint16_t token;
  if (type == DRIVE_TYPE && decode_drive(data, length, &board->speed)) {
    board->commanded_ms = now_ms;
  } else if (type == PING_TYPE && decode_ping(data, length, &token)) {
    encode_status(token, board->reply);
    board->reply_waiting = true;
  }
}

void board_logic_tick(Board * board, uint32_t now_ms)
{
  if (now_ms - board->commanded_ms > COMMAND_TIMEOUT_MS) {
    board->speed = 0;
  }
}
