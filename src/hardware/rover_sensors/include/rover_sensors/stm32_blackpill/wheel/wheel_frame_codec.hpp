// The fields of a wheel board's frames as values, a field the board marks unknown as NaN. No ROS.
#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include "rover_can_bus/codec/codec.hpp"

namespace rover_sensors
{

// Example:
//   WheelFrameCodec sensors(message, {-32768, -32768, -32768, -32768});
//   const auto values = sensors.read(frame.data, frame.length);  // nullopt: too short
class WheelFrameCodec
{
public:
  WheelFrameCodec() = default;
  // invalid: per field the raw value that means unknown, nullopt for none. May be shorter than
  // the fields.
  explicit WheelFrameCodec(
    rover_can_bus::codec::Message message, std::vector<std::optional<int64_t>> invalid = {});

  // The fields in their order, scaled.
  std::optional<std::vector<double>> read(
    const rover_can_bus::codec::Data & data,
    int length) const;

  uint8_t type() const {return message_.type;}

private:
  rover_can_bus::codec::Message message_;
  std::vector<std::optional<int64_t>> invalid_;
};

}  // namespace rover_sensors
