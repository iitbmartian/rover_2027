// When the buzzers sound. No chip header: the sketch only copies on() to the two pins.
#pragma once

#include <stdint.h>

#include "../config.h"

class BuzzerLogic
{
public:
  static const uint8_t ALARM_OFF = 0;
  static const uint8_t ALARM_UNDER_VOLTAGE = 1;  // both the BMS and the battery pin are low
  static const uint8_t ALARM_BMS_SILENT = 2;     // the BMS is silent and the battery pin is low

  // battery_volts: the pin reading times BATTERY_FACTOR, NaN when not read. pack_volts: from the
  // BMS, NaN when not heard. bms_alive: a frame came within BMS_TIMEOUT_MS.
  void update(uint32_t now_ms, float battery_volts, float pack_volts, bool bms_alive);

  bool on() const {return on_;}
  uint8_t alarm() const {return alarm_;}

private:
  bool low(float volts, float limit) const;

  uint8_t alarm_ = ALARM_OFF;
  bool on_ = false;
  bool pending_ = false;      // under the limit, not for long enough yet
  uint32_t pending_ms_ = 0;   // when it went under
  uint32_t started_ms_ = 0;   // when the alarm, or its pattern, began
};
