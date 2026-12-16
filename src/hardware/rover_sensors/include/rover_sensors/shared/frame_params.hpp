// The CAN values of a board node, read from its parameters. No value is written here as a fallback:
// frame types, lengths, offsets, scales, ids and board names come from configs/can through
// rover_configs, which writes one parameter file for each node. A value that is missing stops the
// node with a message that names the parameter. The reader is RequiredParams of rover_actuators,
// the same class the actuator nodes use.
#pragma once

#include <algorithm>
#include <cstdint>

#include "rover_actuators/shared/required_params.hpp"
#include "rover_can_bus/codec/codec.hpp"

namespace rover_sensors
{

namespace codec = rover_can_bus::codec;

using rover_actuators::RequiredParams;

// The largest value a field of a message can hold, as codec::reading wants it for a reading that is
// a whole number: the widest field counts, as a message has one limit.
//
// Example: the feedback of the wrist is four uint16 fields:
//   codec::reading(feedback_, data, length, largest_reading(feedback_));   // limit 65535
inline int32_t largest_reading(const codec::Message & message)
{
  int64_t largest = 0;
  for (const auto & field : message.fields) {
    int64_t top = INT32_MAX;  // uint32, int32 and float32 go as far as a reading does
    switch (field.type) {
      case codec::Type::kUint8: top = UINT8_MAX; break;
      case codec::Type::kInt8: top = INT8_MAX; break;
      case codec::Type::kUint16: top = UINT16_MAX; break;
      case codec::Type::kInt16: top = INT16_MAX; break;
      default: break;
    }
    largest = std::max(largest, top);
  }
  return static_cast<int32_t>(largest);
}

}  // namespace rover_sensors
