#include "rover_sensors/odrive/odrive_logic.hpp"

#include <limits>

namespace rover_sensors
{
namespace
{

using rover_can_bus::codec::Data;
using rover_can_bus::codec::Field;

std::optional<uint32_t> unsigned_value(const Field & field, const Data & data, int length)
{
  const auto value = rover_can_bus::codec::decode(data, length, field);
  if (!value || !(*value >= 0.0 && *value <= std::numeric_limits<uint32_t>::max())) {
    return std::nullopt;
  }
  return static_cast<uint32_t>(*value);
}

}  // namespace

bool OdriveReadiness::ready(double now) const
{
  return heard_ && now - *heard_ <= config_.heartbeat_timeout &&
         status_.state == config_.closed_loop_state && status_.error == 0 &&
         status_.result == config_.success_result;
}

std::optional<AxisReading> OdriveReadiness::heartbeat(const Data & data, int length, double now)
{
  const auto error = unsigned_value(config_.heartbeat_error, data, length);
  const auto state = unsigned_value(config_.heartbeat_state, data, length);
  const auto result = unsigned_value(config_.heartbeat_result, data, length);
  if (!error || !state || !result) {
    return std::nullopt;
  }
  status_ = {*error, *state, *result};
  heard_ = now;
  was_ready_ = ready(now);
  return AxisReading{status_, was_ready_, false};
}

std::optional<AxisReading> OdriveReadiness::check(double now)
{
  if (!was_ready_ || ready(now)) {
    return std::nullopt;
  }
  was_ready_ = false;
  return AxisReading{status_, false, true};
}

}  // namespace rover_sensors
