#include "rover_actuation/arm_logic.hpp"

#include <cmath>
#include <limits>

namespace rover_actuation
{
namespace
{

std::optional<uint8_t> byte_value(const Field & field, const Data & data, int length)
{
  const auto value = decode(data, length, field);
  if (!value || !(std::round(*value) >= 0.0 && std::round(*value) <= 255.0)) {
    return std::nullopt;
  }
  return static_cast<uint8_t>(std::round(*value));
}

}  // namespace

std::optional<OutFrame> wrist_command(const WristCommandLayout & layout, double vel_l, double vel_r)
{
  OutFrame out{layout.frame, {}};
  if (!encode(out.data, layout.vel_l, vel_l) || !encode(out.data, layout.vel_r, vel_r)) {
    return std::nullopt;
  }
  return out;
}

std::optional<OutFrame> base_command(const BaseCommandLayout & layout, double velocity)
{
  OutFrame out{layout.frame, {}};
  if (!encode(out.data, layout.velocity, velocity)) {
    return std::nullopt;
  }
  return out;
}

std::optional<WristReading> wrist_reading(
  const WristFeedbackLayout & layout, const Data & data, int length)
{
  const auto quad_1 = byte_value(layout.quad_1, data, length);
  const auto quad_2 = byte_value(layout.quad_2, data, length);
  const auto acs_1 = byte_value(layout.acs_1, data, length);
  const auto acs_2 = byte_value(layout.acs_2, data, length);
  const auto up = decode(data, length, layout.up);
  if (!quad_1 || !quad_2 || !acs_1 || !acs_2 || !up) {
    return std::nullopt;
  }
  WristReading reading{*quad_1, *quad_2, *acs_1, *acs_2, {}};
  const auto bits = static_cast<uint64_t>(static_cast<int64_t>(*up));
  for (std::size_t i = 0; i < reading.up_check.size(); ++i) {
    reading.up_check[i] = (bits >> layout.up_bits[i]) & 1U;
  }
  return reading;
}

std::optional<float> base_position(const Field & position, const Data & data, int length)
{
  const auto value = decode(data, length, position);
  if (!value || !(std::abs(*value) <= std::numeric_limits<float>::max())) {
    return std::nullopt;
  }
  return static_cast<float>(*value);
}

}  // namespace rover_actuation
