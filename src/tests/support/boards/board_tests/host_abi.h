// What a board's host.cpp provides, so its logic runs on the PC as the board. Keep it a thin shell:
// every decision stays in the board's portable sources.
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void board_start(const char * link, uint32_t now_ms);  // power up; link: "can", "udp" or "tcp"
// CAN: one frame and its bus id. UDP and TCP: bytes as they arrive, id 0.
void board_receive(uint32_t id, const uint8_t * data, uint32_t length, uint32_t now_ms);
void board_tick(uint32_t now_ms);  // the main loop
// The next frame or packet to send, at most 64 bytes: its length, or -1 when there is none.
int board_take(uint32_t * id, uint8_t * data);
double board_output(const char * name);  // what an actuator is being given now
// The data bytes of a message to ROS, values in the order of the fields: the length, or -1.
int board_encode(const char * message, const double * values, uint8_t * data);
// The values of a message to the board: 0, or -1 when the board refuses the bytes.
int board_decode(const char * message, const uint8_t * data, uint32_t length, double * values);

#ifdef __cplusplus
}
#endif
