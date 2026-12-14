// Decides whether a frame that came in on a board's tx topic may go to the bus. No ROS.
#pragma once

#include <array>
#include <cstdint>
#include <variant>

#include "rover_can/board_rules/bus_map.hpp"
#include "rover_can/can_bus/queue/tx_queue.hpp"
#include "rover_can/frame/frame.hpp"

namespace rover_can
{

// Why a frame was refused, in the order the checks run.
enum class RefusalReason
{
  kWrongNode,    // the node_id is not the board of the topic
  kNotInClass,   // the board's class has no message of this type
  kWrongLength   // the length is not the one of the message
};

struct Refusal
{
  RefusalReason reason;
};

// A frame that may be sent, and how the queue takes it.
struct Accepted
{
  Frame frame;
  Kind kind;
};

// The rule is looked up for the board of the topic only, so a board cannot send for another.
//
// Example:
//   const TxCheck check(map, 5);
//   const auto result = check.check(board_node, msg.node_id, msg.type, msg.length, msg.data);
//   if (const auto * ok = std::get_if<Accepted>(&result)) {driver.send(ok->frame, ok->kind);}
//   else {warn(std::get<Refusal>(result).reason);}
class TxCheck
{
public:
  TxCheck(const BusMap & map, int id_shift)
  : map_(map), id_shift_(id_shift) {}

  // board_node: the board whose tx topic the frame came in on. The rest is the frame as sent.
  std::variant<Accepted, Refusal> check(
    uint8_t board_node, uint8_t node_id, uint8_t type, uint8_t length,
    const std::array<uint8_t, kMaxData> & data) const;

private:
  const BusMap & map_;
  const int id_shift_;
};

}  // namespace rover_can
