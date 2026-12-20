#include "rover_can_bus/can_bus/driver/tx_feed.hpp"

#include <algorithm>

namespace rover_can_bus
{

void merge(std::vector<Frame> & into, const std::vector<Frame> & from)
{
  for (const Frame & frame : from) {
    const auto same = std::find_if(
      into.begin(), into.end(), [&frame](const Frame & f) {return f.id == frame.id;});
    if (same == into.end()) {
      into.push_back(frame);
    } else {
      *same = frame;
    }
  }
}

void TxFeed::drop_pending(uint16_t id)
{
  pending_safe.erase(
    std::remove_if(
      pending_safe.begin(), pending_safe.end(), [id](const Frame & f) {return f.id == id;}),
    pending_safe.end());
}

}  // namespace rover_can_bus
