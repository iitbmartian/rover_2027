#include "rover_can_boards/heartbeat/heartbeat_source.hpp"

#include <random>
#include <utility>

namespace rover_can_boards
{

HeartbeatSource::HeartbeatSource(int value_max, uint32_t seed)
: random_(seed), any_(0, value_max) {}

void HeartbeatSource::set_value_max(int value_max)
{
  any_.param(std::uniform_int_distribution<int>::param_type(0, value_max));
}

void HeartbeatSource::next()
{
  first_ = any_(random_);
  second_ = any_(random_);
}

std::pair<double, double> HeartbeatSource::numbers() const
{
  return {static_cast<double>(first_), static_cast<double>(second_)};
}

}  // namespace rover_can_boards
