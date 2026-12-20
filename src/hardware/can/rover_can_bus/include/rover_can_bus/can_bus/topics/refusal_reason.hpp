// Why a frame on a board's tx topic was refused.
#pragma once

namespace rover_can_bus
{

// In the order the checks of TxCheck run.
enum class RefusalReason
{
  kWrongNode,    // the node_id is not the board of the topic
  kNotInClass,   // the board's class has no message of this type
  kWrongLength   // the length is not the one of the message
};

}  // namespace rover_can_bus
