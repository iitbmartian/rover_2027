// The Daly BMS frames: the requests, and the replies read from a stream of bytes. No chip header.
#pragma once

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include "../config.h"

// What the BMS has said so far, in physical units. A value not heard yet is NaN, or -1 for a count.
struct BmsReadings
{
  float pack_voltage = NAN;       // V
  float current = NAN;            // A, positive while discharging (the BMS sends it the other way)
  float soc = NAN;                // percent
  float remaining_capacity = NAN;  // Ah
  int cycles = -1;
  int charge_mos = -1;            // 1 on, 0 off
  int discharge_mos = -1;
  float temperature_max = NAN;    // degC
  float temperature_min = NAN;
  float cell_voltage[CELL_COUNT];  // V

  BmsReadings()
  {
    for (int i = 0; i < CELL_COUNT; i++) {
      cell_voltage[i] = NAN;
    }
  }
};

class BmsFrames
{
public:
  static const size_t FRAME_LENGTH = 13;
  static const uint8_t COMMANDS[5];  // the requests of one round: 0x90 0x92 0x93 0x94 0x95
  static const size_t COMMAND_COUNT = 5;

  // The 13 bytes of a request for command `cmd`.
  static void request(uint8_t cmd, uint8_t out[FRAME_LENGTH]);

  // Take bytes as the BLE notification gives them: split, joined or with junk. Whole good frames
  // update readings(); anything else is dropped one byte at a time until a frame lines up.
  void push(const uint8_t * data, size_t length, uint32_t now_ms);

  const BmsReadings & readings() const {return readings_;}
  bool heard() const {return heard_;}
  // Seconds since the last good frame, -1 when there never was one.
  float age_seconds(uint32_t now_ms) const;
  // True while the last good frame is not older than BMS_TIMEOUT_MS.
  bool alive(uint32_t now_ms) const;
  uint32_t frames() const {return frames_;}

private:
  void handle(uint8_t cmd, const uint8_t * d);

  BmsReadings readings_;
  uint8_t buffer_[2 * FRAME_LENGTH] = {0};
  size_t length_ = 0;
  bool heard_ = false;
  uint32_t last_ms_ = 0;
  uint32_t frames_ = 0;
};

// When to send which request: one round every BMS_POLL_PERIOD_MS, the requests
// BMS_REQUEST_GAP_MS apart.
class BmsPoller
{
public:
  void start(uint32_t now_ms);
  // True and the command to send when a request is due at now_ms.
  bool due(uint32_t now_ms, uint8_t * cmd);

private:
  uint32_t round_start_ms_ = 0;
  size_t next_ = 0;
};
