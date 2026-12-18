/**
  * @file    heartbeat_reply.h
  * @brief   The 8 bytes of heartbeat_reply: the sum of the request, the state bits, the protocol
  *          version, the configuration hash and the last applied sequence. No HAL.
  */
#ifndef HEARTBEAT_REPLY_H
#define HEARTBEAT_REPLY_H

#include <stdint.h>

#define HEARTBEAT_REPLY_LENGTH_BYTES 8

// bit numbers of the state byte, as the status bits of configs/can/boards.yaml
#define REPLY_BIT_RESTARTED 0
#define REPLY_BIT_LIMIT_LEFT 1
#define REPLY_BIT_LIMIT_RIGHT 2
#define REPLY_BIT_STEER_CUT 3
#define REPLY_BIT_MAGNET_LOST 4
#define REPLY_BIT_MOTORS_TIMED_OUT 5

// byte 0,1 sum (LE), 2 state, 3 version, 4,5 hash (LE), 6 last sequence, 7 overflows (0)
void heartbeat_reply_pack(uint8_t out[HEARTBEAT_REPLY_LENGTH_BYTES], uint16_t sum, uint8_t state,
                          uint8_t version, uint16_t hash, uint8_t last_sequence);

#endif /* HEARTBEAT_REPLY_H */
