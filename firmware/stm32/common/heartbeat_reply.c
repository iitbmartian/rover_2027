#include "heartbeat_reply.h"

void heartbeat_reply_pack(uint8_t out[HEARTBEAT_REPLY_LENGTH_BYTES], uint16_t sum, uint8_t state,
                          uint8_t version, uint16_t hash, uint8_t last_sequence, uint8_t overflows){
    out[0] = (uint8_t)(sum & 0xFFu);
    out[1] = (uint8_t)(sum >> 8);
    out[2] = state;
    out[3] = version;
    out[4] = (uint8_t)(hash & 0xFFu);
    out[5] = (uint8_t)(hash >> 8);
    out[6] = last_sequence;
    out[7] = overflows;
}

uint8_t heartbeat_state_byte(const HeartbeatState *state){
    uint8_t byte = 0;
    if (state->restarted) byte |= 1u << REPLY_BIT_RESTARTED;
    if (state->limit_left) byte |= 1u << REPLY_BIT_LIMIT_LEFT;
    if (state->limit_right) byte |= 1u << REPLY_BIT_LIMIT_RIGHT;
    if (state->steer_cut) byte |= 1u << REPLY_BIT_STEER_CUT;
    if (state->magnet_lost) byte |= 1u << REPLY_BIT_MAGNET_LOST;
    if (state->motors_timed_out) byte |= 1u << REPLY_BIT_MOTORS_TIMED_OUT;
    return byte;
}
