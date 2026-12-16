// The checks of a board's spec before BusMonitor takes it. No ROS. A bad value throws
// std::invalid_argument whose message starts with the parameter name.
#pragma once

#include <cstdint>

#include "rover_can_bus/can_manager/health/board_state.hpp"

namespace rover_can_bus
{

// Node id and types within the id_shift, lengths up to 8, and no type twice for one direction.
//
// Example:
//   check_board(spec, 5);  // throws for "device.fr.node_id: 99 is not in 0 to 63"
void check_board(const BoardSpec & board, int64_t id_shift);

}  // namespace rover_can_bus
