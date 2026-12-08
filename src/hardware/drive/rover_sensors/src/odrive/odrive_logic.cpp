#include "rover_sensors/odrive/odrive_logic.hpp"

#include <limits>

namespace rover_sensors
{
namespace
{

using rover_can::codec::Data;
using rover_can::codec::Field;

std::optional<uint32_t> unsigned_value(const Field & field, const Data & data, int length)
{
  const auto value = rover_can::codec::decode(data, length, field);
  if (!value || !(*value >= 0.0 && *value <= std::numeric_limits<uint32_t>::max())) {
    return std::nullopt;
  }
  return static_cast<uint32_t>(*value);
}

}  // namespace

bool OdriveReadiness::ready(std::size_t axis, double now) const
{
  const Axis & a = axes_[axis];
  return a.heard && now - *a.heard <= config_.heartbeat_timeout &&
         a.status.state == config_.closed_loop_state && a.status.error == 0 &&
         a.status.result == config_.success_result;
}

std::optional<AxisReading> OdriveReadiness::heartbeat(
  std::size_t axis, const Data & data, int length, double now)
{
  if (axis >= kAxes || !config_.active[axis]) {
    return std::nullopt;
  }
  const auto error = unsigned_value(config_.heartbeat_error, data, length);
  const auto state = unsigned_value(config_.heartbeat_state, data, length);
  const auto result = unsigned_value(config_.heartbeat_result, data, length);
  if (!error || !state || !result) {
    return std::nullopt;
  }
  Axis & a = axes_[axis];
  a.status = {*error, *state, *result};
  a.heard = now;
  a.was_ready = ready(axis, now);
  return AxisReading{a.status, a.was_ready, false};
}

std::optional<AxisReading> OdriveReadiness::check(std::size_t axis, double now)
{
  Axis & a = axes_[axis];
  if (!a.was_ready || ready(axis, now)) {
    return std::nullopt;
  }
  a.was_ready = false;
  return AxisReading{a.status, false, true};
}

}  // namespace rover_sensors
