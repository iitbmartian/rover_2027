#include "rover_can/codec/heartbeat_source.hpp"

namespace rover_can::codec
{

HeartbeatSource::HeartbeatSource(int value_max, uint32_t seed)
: random_(seed), any_(0, value_max) {}

void HeartbeatSource::next()
{
  first_ = any_(random_);
  second_ = any_(random_);
}

std::pair<double, double> HeartbeatSource::numbers() const
{
  return {static_cast<double>(first_), static_cast<double>(second_)};
}

}  // namespace rover_can::codec
