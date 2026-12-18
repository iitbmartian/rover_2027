#include "motor_frame.h"

#define BOARD_TIME_MASK 0x3Fu
#define LIMIT1_BIT 0x40u
#define LIMIT2_BIT 0x80u

void motor_frame_pack(const MotorSample *sample, uint8_t out[MOTOR_FRAME_LENGTH]){
    out[0] = (uint8_t)((sample->board_time & BOARD_TIME_MASK)
                       | (sample->limit1 ? LIMIT1_BIT : 0u) | (sample->limit2 ? LIMIT2_BIT : 0u));
    out[1] = (uint8_t)sample->current;
    out[2] = (uint8_t)(sample->encoder & 0xFFu);
    out[3] = (uint8_t)(sample->encoder >> 8);
    out[4] = (uint8_t)(sample->magnet & 0xFFu);
    out[5] = (uint8_t)(sample->magnet >> 8);
    out[6] = (uint8_t)((uint16_t)sample->rate & 0xFFu);
    out[7] = (uint8_t)((uint16_t)sample->rate >> 8);
}

bool motor_frame_unpack(const uint8_t in[MOTOR_FRAME_LENGTH], MotorSample *sample){
    if (in == 0 || sample == 0) return false;
    sample->board_time = (uint8_t)(in[0] & BOARD_TIME_MASK);
    sample->limit1 = (in[0] & LIMIT1_BIT) != 0u;
    sample->limit2 = (in[0] & LIMIT2_BIT) != 0u;
    sample->current = (int8_t)in[1];
    sample->encoder = (uint16_t)(in[2] | (in[3] << 8));
    sample->magnet = (uint16_t)(in[4] | (in[5] << 8));
    sample->rate = (int16_t)(uint16_t)(in[6] | (in[7] << 8));
    return true;
}
