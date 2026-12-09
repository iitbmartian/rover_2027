#include "rover_actuators/stm32_blackpill/wheel/heartbeat_source.hpp"

namespace rover_actuators
{

HeartbeatSource::HeartbeatSource(int value_max, uint32_t seed)
: random_(seed), any_(0, value_max) {}

void HeartbeatSource::next()
{
  first_ = any_(random_);
  second_ = any_(random_);
}

std::pair<double, double> HeartbeatSource::of(std::size_t wheel) const
{
  const int offset = static_cast<int>(wheel);
  return {static_cast<double>(first_ + offset), static_cast<double>(second_ + offset)};
}

}  // namespace rover_actuators
