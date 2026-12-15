// The text line the power box sends to the Pi. The field order, kinds and scales are those of
// configs/health/power_box.yaml and docs/hardware/power_box_packet.md. No chip header.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "bms_frames.h"

// Everything one packet carries. A value not known is NaN, or -1 for a whole number.
struct PowerBoxValues
{
  uint32_t sequence = 0;
  uint32_t uptime_s = 0;
  int wifi_rssi = 0;                // dBm
  int buzzer_alarm = 0;             // BuzzerLogic::ALARM_*
  float bms_age = -1.0f;            // s since the last BMS frame, -1 never
  float current_sensor_volts = NAN;  // V, after SENSOR_FACTOR
  float battery_volts = NAN;        // V, after BATTERY_FACTOR
  float box_temperature = NAN;      // degC
  float box_humidity = NAN;         // %RH
  BmsReadings bms;
};

class PacketLine
{
public:
  // Write PB<version>,<fields>*<checksum> into out as text ending in 0. Returns the length without
  // the 0, or 0 when it does not fit in capacity.
  static size_t write(const PowerBoxValues & values, char * out, size_t capacity);
};
