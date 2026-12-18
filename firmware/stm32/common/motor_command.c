#include "motor_command.h"

static int16_t int16_at(const uint8_t *data){
    return (int16_t)(data[0] | (data[1] << 8));
}

bool motor_command_unpack(const uint8_t *data, uint8_t length, int16_t raw_max, int16_t *drive,
                          int16_t *steer, uint8_t *sequence){
    if (length != MOTOR_COMMAND_LENGTH) return false;
    int16_t d = int16_at(data);
    int16_t s = int16_at(data + 2);
    if (d > raw_max || d < -raw_max || s > raw_max || s < -raw_max) return false;
    *drive = d;
    *steer = s;
    *sequence = data[4];
    return true;
}

bool heartbeat_request_sum(const uint8_t *data, uint8_t length, uint16_t *sum){
    if (length < HEARTBEAT_REQUEST_LENGTH) return false;
    *sum = (uint16_t)((uint16_t)data[0] + data[1]);
    return true;
}
