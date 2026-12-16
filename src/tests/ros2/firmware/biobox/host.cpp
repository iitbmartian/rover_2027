// The BIOBOX board on the PC: a thin shell over biobox_logic.cpp.
// The control socket carries packets [type, length, data]. The camera feed is not
// here: board_encode("feed_header") lets test_feed.py read its header bytes.
#include <string.h>

#include <string>

#include "biobox_logic.hpp"
#include "host_abi.h"

namespace
{

biobox::Board board;

}  // namespace

void board_start(const char *, uint32_t)
{
  board = biobox::Board();
}

void board_receive(uint32_t, const uint8_t * data, uint32_t length, uint32_t now_ms)
{
  board.Receive(data, length, now_ms);
}

void board_tick(uint32_t now_ms)
{
  board.Tick(now_ms);
}

int board_take(uint32_t * id, uint8_t * data)
{
  const size_t length = board.TakePacket(data, PACKET_HEADER_BYTES + PACKET_DATA_MAX_BYTES);
  if (length == 0) {
    return -1;
  }
  *id = 0;
  return static_cast<int>(length);
}

double board_output(const char * name)
{
  return std::string(name) == "led" ? board.led() : board.peltier();
}

int board_encode(const char * message, const double * values, uint8_t * data)
{
  const std::string name(message);
  if (name == "state") {
    return static_cast<int>(biobox::Wire::EncodeState(
        static_cast<uint8_t>(values[0]), static_cast<uint8_t>(values[1]),
        static_cast<uint8_t>(values[2]), data));
  }
  if (name == "feed_header") {
    return static_cast<int>(biobox::Wire::EncodeFeedHeader(
        static_cast<uint32_t>(values[0]), static_cast<uint32_t>(values[1]),
        static_cast<uint32_t>(values[2]), data));
  }
  return -1;
}

int board_decode(const char * message, const uint8_t * data, uint32_t length, double * values)
{
  const std::string name(message);
  biobox::RelayCommand command;
  uint8_t token = 0;
  if (name == "relay_command" && biobox::Wire::DecodeRelayCommand(data, length, &command)) {
    values[0] = command.led;
    values[1] = command.peltier;
    return 0;
  }
  if (name == "state_request" && biobox::Wire::DecodeStateRequest(data, length, &token)) {
    values[0] = token;
    return 0;
  }
  return -1;
}
