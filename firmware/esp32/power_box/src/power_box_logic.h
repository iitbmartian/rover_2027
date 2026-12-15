// All the decisions of the power box, in one place: the sketch only reads pins, moves bytes and
// copies buzzer_on() to the buzzer pins. No chip header, so it runs on a PC in the tests.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "bms_frames.h"
#include "buzzer_logic.h"
#include "packet_line.h"

class PowerBox
{
public:
  static const size_t PACKET_CAPACITY = 320;  // the line is about 160 bytes

  void start(uint32_t now_ms);

  // What the sketch read this loop. Millivolts at the pin, NaN when not read.
  void set_pins(float sensor_pin_mv, float battery_pin_mv);
  void set_climate(float temperature, float humidity);  // NaN when the DHT11 failed
  void set_wifi(int rssi);                              // dBm, 0 while not joined

  // Bytes of one BLE notification from the BMS.
  void on_bms_bytes(const uint8_t * data, size_t length, uint32_t now_ms);

  // The main loop: the buzzer, the next BMS request and the packet once a SEND_PERIOD_MS.
  void tick(uint32_t now_ms);

  bool buzzer_on() const {return buzzer_.on();}
  // True and the 13 bytes when a BMS request is waiting to be written.
  bool take_request(uint8_t out[BmsFrames::FRAME_LENGTH]);
  // True and the line when a packet is waiting to be sent. The pointer holds until the next tick.
  bool take_packet(const char ** line, size_t * length);

private:
  BmsFrames bms_;
  BmsPoller poller_;
  BuzzerLogic buzzer_;
  PowerBoxValues values_;
  float sensor_pin_mv_ = NAN;
  float battery_pin_mv_ = NAN;
  uint32_t start_ms_ = 0;
  uint32_t last_send_ms_ = 0;
  uint32_t sequence_ = 0;
  bool request_waiting_ = false;
  uint8_t request_[BmsFrames::FRAME_LENGTH] = {0};
  bool packet_waiting_ = false;
  size_t packet_length_ = 0;
  char packet_[PACKET_CAPACITY] = {0};
};
