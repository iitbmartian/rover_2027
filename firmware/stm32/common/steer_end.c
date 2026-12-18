#include "steer_end.h"

#include <stddef.h>

#include "motor_calibration.h"

void steer_end_init(SteerEnd *end, uint16_t zero, bool invert){
    end->zero = end->built_zero = zero;
    end->invert = end->built_invert = invert;
    end->enabled = true;
}

bool steer_end_take(SteerEnd *end, const uint8_t *data, uint8_t length){
    if (data == NULL || length < STEER_END_MESSAGE_LENGTH) return false;
    uint16_t zero = (uint16_t)(data[0] | (data[1] << 8));
    if (zero != STEER_END_BUILT_IN && zero >= MAGNET_COUNTS_PER_REV) return false;
    if (data[2] > 1u || data[3] > 1u) return false;
    bool built = zero == STEER_END_BUILT_IN;
    end->zero = built ? end->built_zero : zero;
    end->invert = built ? end->built_invert : data[2] != 0u;
    end->enabled = data[3] != 0u;
    return true;
}

bool steer_end_hit(const SteerEnd *end, uint16_t magnet_raw, int16_t steer, int16_t limit){
    if (!end->enabled || steer == 0) return false;
    int32_t angle = (int32_t)magnet_counts(magnet_raw, end->zero, end->invert);
    if (angle >= (int32_t)(MAGNET_COUNTS_PER_REV / 2u)) angle -= (int32_t)MAGNET_COUNTS_PER_REV;
    return (steer > 0 && angle >= limit) || (steer < 0 && angle <= -limit);
}
