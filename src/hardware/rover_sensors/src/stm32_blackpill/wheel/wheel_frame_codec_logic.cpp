#include "rover_sensors/stm32_blackpill/wheel/wheel_frame_codec.hpp"

#include <limits>
#include <utility>

namespace rover_sensors
{

WheelFrameCodec::WheelFrameCodec(
  rover_can_bus::codec::Message message, std::vector<std::optional<int64_t>> invalid)
: message_(std::move(message)), invalid_(std::move(invalid)) {}

std::optional<std::vector<double>> WheelFrameCodec::read(
  const rover_can_bus::codec::Data & data, int length) const
{
  if (length < message_.length) {
    return std::nullopt;
  }
  std::vector<double> values;
  for (std::size_t i = 0; i < message_.fields.size(); ++i) {
    const auto & field = message_.fields[i];
    const auto value = rover_can_bus::codec::decode(data, length, field);
    if (!value) {
      return std::nullopt;
    }
    const bool unknown = i < invalid_.size() && invalid_[i] &&
      *value == static_cast<double>(*invalid_[i]) * field.scale;
    values.push_back(unknown ? std::numeric_limits<double>::quiet_NaN() : *value);
  }
  return values;
}

}  // namespace rover_sensors
