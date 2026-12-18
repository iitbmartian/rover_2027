/**
  * @file    command_rules.h
  * @brief   The rules F1 to F5 for the motors command (docs/hardware/board-firmware.md): a frame
  *          is old when its sequence is not ahead of the last applied one, the sequence 0 is the
  *          safe frame, and the command is stale after a timeout. The board applies only the
  *          newest frame of a receive pass (F1) and holds zero until the first frame (F4). No HAL.
  */
#ifndef FIRMWARE__STM32__COMMON__COMMAND_RULES_H_
#define FIRMWARE__STM32__COMMON__COMMAND_RULES_H_

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  uint8_t last_sequence;    // 1..255 of the last applied frame, 0: none since reset
  bool timed_out;           // no fresh frame for the timeout, true from reset until the first frame
  uint32_t last_tick;       // ms of the last accepted frame
} CommandRules;

// F4: nothing applied, timed out.
void command_rules_init(CommandRules *rules);
// F2: true when the frame is applied. The sequence counts 1 to 255 and wraps to 1; a frame up to
// 127 ahead is new, anything else is old. Sequence 0 (the safe frame) is always applied and keeps
// the last sequence. The first frame after reset is applied. A frame that is applied clears
// timed_out and restarts the timer.
bool command_rules_accept(CommandRules *rules, uint8_t sequence, uint32_t now_ms);
// F3: true, and timed_out set, once timeout_ms has passed since the last accepted frame.
bool command_rules_expired(CommandRules *rules, uint32_t now_ms, uint32_t timeout_ms);

#endif  // FIRMWARE__STM32__COMMON__COMMAND_RULES_H_
