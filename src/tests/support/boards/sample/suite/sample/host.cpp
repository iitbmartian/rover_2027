// The sample board on the PC. CAN: id = node << 5 | type. Wi-Fi: packets of [type, length, data].
#include <cstring>
#include <deque>
#include <string>
#include <vector>

extern "C" {
#include "logic.h"
}
#include "host_abi.h"

namespace
{

struct Host
{
  Board board{};
  bool can = true;
  std::vector<uint8_t> stream;  // Wi-Fi bytes not yet a whole packet
  std::deque<std::vector<uint8_t>> out;

  void packets(uint32_t now_ms)
  {
    while (stream.size() >= 2 && stream.size() >= 2u + stream[1]) {
      board_logic_message(&board, stream[0], stream.data() + 2, stream[1], now_ms);
      stream.erase(stream.begin(), stream.begin() + 2 + stream[1]);
    }
  }
} host;

}  // namespace

void board_start(const char * link, uint32_t)
{
  host = Host{};
  host.can = std::string(link) == "can";
  board_logic_start(&host.board);
}

void board_receive(uint32_t id, const uint8_t * data, uint32_t length, uint32_t now_ms)
{
  if (!host.can) {
    host.stream.insert(host.stream.end(), data, data + length);
    host.packets(now_ms);
  } else if (id >> 5 == NODE_ID) {
    board_logic_message(&host.board, id & 31, data, length, now_ms);
  }
}

void board_tick(uint32_t now_ms)
{
  board_logic_tick(&host.board, now_ms);
  if (!host.board.reply_waiting) {
    return;
  }
  host.board.reply_waiting = false;
  std::vector<uint8_t> bytes(host.board.reply, host.board.reply + STATUS_LENGTH);
  if (!host.can) {
    bytes.insert(bytes.begin(), {STATUS_TYPE, STATUS_LENGTH});
  }
  host.out.push_back(bytes);
}

int board_take(uint32_t * id, uint8_t * data)
{
  if (host.out.empty()) {
    return -1;
  }
  const auto bytes = host.out.front();
  host.out.pop_front();
  *id = host.can ? (NODE_ID << 5 | STATUS_TYPE) : 0;
  std::memcpy(data, bytes.data(), bytes.size());
  return static_cast<int>(bytes.size());
}

double board_output(const char *) {return host.board.speed;}

int board_encode(const char * message, const double * values, uint8_t * data)
{
  if (std::string(message) != "status") {
    return -1;
  }
  encode_status(static_cast<uint16_t>(values[0]), data);
  return STATUS_LENGTH;
}

int board_decode(const char * message, const uint8_t * data, uint32_t length, double * values)
{
  if (std::string(message) == "drive") {
    return decode_drive(data, length, values) ? 0 : -1;
  }
  uint16_t token = 0;
  if (std::string(message) != "ping" || !decode_ping(data, length, &token)) {
    return -1;
  }
  values[0] = token;
  return 0;
}
