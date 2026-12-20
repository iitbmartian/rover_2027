#include "rover_can_bus/can_bus/topics/tx_check.hpp"

#include <algorithm>

namespace rover_can_bus
{

std::variant<Accepted, Refusal> TxCheck::check(
  uint8_t board_node, uint8_t node_id, uint8_t type, uint8_t length,
  const std::array<uint8_t, kMaxData> & data) const
{
  if (node_id != board_node) {
    return Refusal{RefusalReason::kWrongNode};
  }
  const TxRule * rule = map_.find(board_node, type);
  if (rule == nullptr) {
    return Refusal{RefusalReason::kNotInClass};
  }
  if (length != rule->length) {
    return Refusal{RefusalReason::kWrongLength};
  }
  Accepted accepted;
  accepted.kind = rule->kind;
  accepted.frame.id = make_id(node_id, type, id_shift_);
  accepted.frame.length = rule->length;
  std::copy_n(data.begin(), rule->length, accepted.frame.data.begin());
  return accepted;
}

}  // namespace rover_can_bus
