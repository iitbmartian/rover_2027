#include "motor_calibration.h"

#include <math.h>

uint16_t magnet_counts(uint16_t raw, uint16_t zero, bool invert){
    int32_t turn = (int32_t)MAGNET_COUNTS_PER_REV;
    int32_t angle = (int32_t)(raw & 0x0FFFu);
    int32_t value = invert ? -angle - (int32_t)zero : angle - (int32_t)zero;
    value %= turn;
    if (value < 0) value += turn;
    return (uint16_t)value;
}

int8_t current_counts(uint16_t adc, float offset, float scale, float frame_scale){
    if (scale == 0.0f || !(frame_scale > 0.0f)) return (int8_t)-128;
    float value = ((float)adc - offset) * scale / frame_scale;
    if (value > 127.0f) value = 127.0f;
    if (value < -127.0f) value = -127.0f;
    return (int8_t)lroundf(value);
}

int16_t rate_counts(int16_t gyro){
    return gyro == -32768 ? (int16_t)-32767 : gyro;
}
