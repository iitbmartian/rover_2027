#include "rover_can_bus/can_manager/health/board_checks.hpp"

#include <array>
#include <map>
#include <string>

#include "rover_can_bus/board_rules/value_checks.hpp"
#include "rover_can_bus/frame/frame.hpp"

namespace rover_can_bus
{

void check_board(const BoardSpec & board, int64_t id_shift)
{
  const std::string key = "device." + board.name;
  const int64_t max_node = (1 << (kIdBits - id_shift)) - 1;
  const int64_t max_type = (1 << id_shift) - 1;
  if (board.node_id < 0 || board.node_id > max_node) {
    fail(key + ".node_id", std::to_string(board.node_id) + " is not in 0 to " +
      std::to_string(max_node));
  }
  positive(key + ".silent_after", board.silent_after);
  std::array<std::map<int64_t, int64_t>, 2> types;  // received and sent: type -> length
  for (const auto & type : board.types) {
    const std::string message = key + " message " + type.name;
    if (type.type < 0 || type.type > max_type) {
      fail(message + ".type", std::to_string(type.type) + " is not in 0 to " +
        std::to_string(max_type));
    }
    if (type.length < 0 || type.length > static_cast<int64_t>(kMaxData)) {
      fail(message + ".length", std::to_string(type.length) + " is not in 0 to 8");
    }
    if (!types[type.sent ? 1 : 0].emplace(type.type, type.length).second) {
      fail(message + ".type", std::to_string(type.type) + " is used twice for this board");
    }
    // sent and received under one type: only the length tells the two apart
    const auto other = types[type.sent ? 0 : 1].find(type.type);
    if (other != types[type.sent ? 0 : 1].end() && other->second == type.length) {
      fail(message + ".length", "type " + std::to_string(type.type) +
        " is sent and received, so the two lengths must differ");
    }
  }
}

}  // namespace rover_can_bus
