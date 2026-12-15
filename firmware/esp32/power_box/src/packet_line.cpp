#include "packet_line.h"

#include <inttypes.h>
#include <math.h>
#include <stdio.h>

namespace
{
// Appends text to out at length, never past capacity; false once it did not fit.
class Writer
{
public:
  Writer(char * out, size_t capacity)
  : out_(out), capacity_(capacity) {}

  void text(const char * text)
  {
    for (; *text != 0 && ok_; text++) {
      put(*text);
    }
  }

  void number(float value, int decimals)
  {
    if (isnan(value) || isinf(value)) {
      text("nan");
      return;
    }
    char digits[24];
    snprintf(digits, sizeof(digits), "%.*f", decimals, static_cast<double>(value));
    text(digits);
  }

  void whole(int64_t value)
  {
    char digits[16];
    snprintf(digits, sizeof(digits), "%" PRId64, value);
    text(digits);
  }

  void field_float(float value, int decimals)
  {
    text(",");
    number(value, decimals);
  }

  void field_whole(int64_t value)
  {
    text(",");
    whole(value);
  }

  uint8_t checksum() const
  {
    uint8_t sum = 0;
    for (size_t i = 0; i < length_; i++) {
      sum ^= static_cast<uint8_t>(out_[i]);
    }
    return sum;
  }

  bool finish(uint8_t sum)
  {
    char tail[8];
    snprintf(tail, sizeof(tail), "*%02X", static_cast<unsigned>(sum));
    text(tail);
    if (ok_) {
      out_[length_] = 0;
    }
    return ok_;
  }

  size_t length() const {return length_;}

private:
  void put(char c)
  {
    if (length_ + 1 >= capacity_) {  // keeps room for the 0
      ok_ = false;
      return;
    }
    out_[length_++] = c;
  }

  char * out_;
  size_t capacity_;
  size_t length_ = 0;
  bool ok_ = true;
};
}  // namespace

size_t PacketLine::write(const PowerBoxValues & v, char * out, size_t capacity)
{
  Writer line(out, capacity);
  char head[16];
  snprintf(head, sizeof(head), "PB%d", PACKET_VERSION);
  line.text(head);
  line.field_whole(static_cast<int64_t>(v.sequence));
  line.field_whole(static_cast<int64_t>(v.uptime_s));
  line.field_whole(v.wifi_rssi);
  line.field_whole(v.buzzer_alarm);
  line.field_float(v.bms_age, 1);
  line.field_float(v.current_sensor_volts, 3);
  line.field_float(v.battery_volts, 3);
  line.field_float(v.box_temperature, 1);
  line.field_float(v.box_humidity, 1);
  line.field_float(v.bms.pack_voltage, 1);
  line.field_float(v.bms.current, 1);
  line.field_float(v.bms.soc, 1);
  line.field_float(v.bms.remaining_capacity, 3);
  line.field_whole(v.bms.cycles);
  line.field_whole(v.bms.charge_mos);
  line.field_whole(v.bms.discharge_mos);
  line.field_float(v.bms.temperature_max, 1);
  line.field_float(v.bms.temperature_min, 1);
  for (int i = 0; i < CELL_COUNT; i++) {
    line.field_float(v.bms.cell_voltage[i], 3);
  }
  return line.finish(line.checksum()) ? line.length() : 0;
}
