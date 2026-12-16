#include "rover_can_bus/can_bus/driver/board_counters.hpp"

namespace rover_can_bus
{

void BoardCounters::refuse(RefusalReason reason)
{
  switch (reason) {
    case RefusalReason::kWrongNode:
      ++refused_wrong_node;
      break;
    case RefusalReason::kNotInClass:
      ++refused_not_in_class;
      break;
    case RefusalReason::kWrongLength:
      ++refused_wrong_length;
      break;
  }
}

BoardStats BoardCounters::snapshot() const
{
  BoardStats stats;
  stats.rx_frames = rx_frames;
  stats.sent = sent;
  stats.replaced = replaced;
  stats.refused_wrong_node = refused_wrong_node;
  stats.refused_not_in_class = refused_not_in_class;
  stats.refused_wrong_length = refused_wrong_length;
  stats.refused_stopped = refused_stopped;
  stats.refused_queue_full = refused_queue_full;
  stats.safe_frames = safe_frames;
  stats.heartbeats = heartbeats;
  return stats;
}

}  // namespace rover_can_bus
