#include "power_box_logic.h"

#include <math.h>

void PowerBox::start(uint32_t now_ms)
{
  *this = PowerBox();
  start_ms_ = now_ms;
  last_send_ms_ = now_ms;
  poller_.start(now_ms);
}

void PowerBox::set_pins(float sensor_pin_mv, float battery_pin_mv)
{
  sensor_pin_mv_ = sensor_pin_mv;
  battery_pin_mv_ = battery_pin_mv;
}

void PowerBox::set_climate(float temperature, float humidity)
{
  values_.box_temperature = temperature;
  values_.box_humidity = humidity;
}

void PowerBox::set_wifi(int rssi)
{
  values_.wifi_rssi = rssi;
}

void PowerBox::on_bms_bytes(const uint8_t * data, size_t length, uint32_t now_ms)
{
  bms_.push(data, length, now_ms);
}

bool PowerBox::take_request(uint8_t out[BmsFrames::FRAME_LENGTH])
{
  if (!request_waiting_) {
    return false;
  }
  for (size_t i = 0; i < BmsFrames::FRAME_LENGTH; i++) {
    out[i] = request_[i];
  }
  request_waiting_ = false;
  return true;
}

bool PowerBox::take_packet(const char ** line, size_t * length)
{
  if (!packet_waiting_) {
    return false;
  }
  *line = packet_;
  *length = packet_length_;
  packet_waiting_ = false;
  return true;
}

void PowerBox::tick(uint32_t now_ms)
{
  const float sensor_volts = sensor_pin_mv_ / 1000.0f * static_cast<float>(SENSOR_FACTOR);
  const float battery_volts = battery_pin_mv_ / 1000.0f * static_cast<float>(BATTERY_FACTOR);
  // the buzzer decides first and on its own: it needs neither Wi-Fi nor a reply from the Pi
  buzzer_.update(now_ms, battery_volts, bms_.readings().pack_voltage, bms_.alive(now_ms));

  uint8_t command = 0;
  if (!request_waiting_ && poller_.due(now_ms, &command)) {
    BmsFrames::request(command, request_);
    request_waiting_ = true;
  }

  if (static_cast<uint32_t>(now_ms - last_send_ms_) < SEND_PERIOD_MS) {
    return;
  }
  last_send_ms_ = now_ms;
  values_.sequence = sequence_++;
  values_.uptime_s = static_cast<uint32_t>(now_ms - start_ms_) / 1000;
  values_.buzzer_alarm = buzzer_.alarm();
  values_.bms_age = bms_.age_seconds(now_ms);
  values_.current_sensor_volts = sensor_volts;
  values_.battery_volts = battery_volts;
  values_.bms = bms_.readings();
  packet_length_ = PacketLine::write(values_, packet_, PACKET_CAPACITY);
  packet_waiting_ = packet_length_ > 0;
}
