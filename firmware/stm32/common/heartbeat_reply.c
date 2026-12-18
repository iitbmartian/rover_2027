#include "heartbeat_reply.h"

void heartbeat_reply_pack(uint8_t out[HEARTBEAT_REPLY_LENGTH_BYTES], uint16_t sum, uint8_t state,
                          uint8_t version, uint16_t hash, uint8_t last_sequence){
    out[0] = (uint8_t)(sum & 0xFFu);
    out[1] = (uint8_t)(sum >> 8);
    out[2] = state;
    out[3] = version;
    out[4] = (uint8_t)(hash & 0xFFu);
    out[5] = (uint8_t)(hash >> 8);
    out[6] = last_sequence;
    out[7] = 0;
}
