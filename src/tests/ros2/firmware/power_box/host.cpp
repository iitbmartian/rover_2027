// The power box logic on the PC. Thin: every decision is in firmware/esp32/power_box/src.
//
// board_receive id 0: bytes of one BLE notification from the BMS.
// board_receive id 1: the readings of the sketch, as five little endian floats: sensor pin mV,
//   battery pin mV, box temperature, box humidity, Wi-Fi dBm.
// board_take id 0: a packet line, in chunks of at most 64 bytes, the last one ends with a 0 byte.
// board_take id 1: a request for the BMS, 13 bytes.
// board_output "buzzer": 1 while the buzzers sound. "alarm" is not offered: read it from the
// packet.
#include <cstring>
#include <deque>
#include <string>
#include <utility>
#include <vector>

#include "src/power_box_logic.h"
#include "host_abi.h"

namespace
{

struct Host
{
  PowerBox box;
  std::deque<std::pair<uint32_t, std::vector<uint8_t>>> out;
} host;

}  // namespace

void board_start(const char *, uint32_t now_ms)
{
  host.out.clear();
  host.box.start(now_ms);
}

void board_receive(uint32_t id, const uint8_t * data, uint32_t length, uint32_t now_ms)
{
  if (id == 0) {
    host.box.on_bms_bytes(data, length, now_ms);
    return;
  }
  float values[5];
  if (id != 1 || length != sizeof(values)) {
    return;
  }
  std::memcpy(values, data, sizeof(values));
  host.box.set_pins(values[0], values[1]);
  host.box.set_climate(values[2], values[3]);
  host.box.set_wifi(static_cast<int>(values[4]));
}

void board_tick(uint32_t now_ms)
{
  host.box.tick(now_ms);
  uint8_t request[BmsFrames::FRAME_LENGTH];
  if (host.box.take_request(request)) {
    host.out.push_back({1, std::vector<uint8_t>(request, request + sizeof(request))});
  }
  const char * line = nullptr;
  size_t length = 0;
  if (host.box.take_packet(&line, &length)) {
    const uint8_t * bytes = reinterpret_cast<const uint8_t *>(line);
    for (size_t at = 0; at <= length; at += 64) {  // the 0 at the end goes with the last chunk
      const size_t end = at + 64 < length + 1 ? at + 64 : length + 1;
      host.out.push_back({0, std::vector<uint8_t>(bytes + at, bytes + end)});
    }
  }
}

int board_take(uint32_t * id, uint8_t * data)
{
  if (host.out.empty()) {
    return -1;
  }
  const auto item = host.out.front();
  host.out.pop_front();
  *id = item.first;
  std::memcpy(data, item.second.data(), item.second.size());
  return static_cast<int>(item.second.size());
}

double board_output(const char * name)
{
  return std::string(name) == "buzzer" && host.box.buzzer_on() ? 1.0 : 0.0;
}

int board_encode(const char *, const double *, uint8_t *) {return -1;}

int board_decode(const char *, const uint8_t *, uint32_t, double *) {return -1;}
