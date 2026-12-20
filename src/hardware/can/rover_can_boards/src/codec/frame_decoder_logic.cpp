#include "rover_can_boards/codec/frame_decoder.hpp"

#include <cmath>
#include <limits>
#include <string>
#include <utility>

namespace rover_can_boards
{

namespace codec = rover_can_bus::codec;

FrameDecoder::FrameDecoder(std::vector<FrameRule> rules)
: rules_(std::move(rules)) {}

Decoding FrameDecoder::take(uint8_t type, const codec::Data & data, int length) const
{
  Decoding found;
  for (const FrameRule & rule : rules_) {
    if (rule.type != type) {
      continue;
    }
    found.listed = true;
    found.frame = rule.name;
    if (length < rule.length) {
      found.refusal = "frame " + rule.name + " has " + std::to_string(length) + " bytes, needs " +
        std::to_string(rule.length);
      return found;
    }
    for (const FieldRule & item : rule.fields) {
      codec::Field raw_field = item.field;
      raw_field.scale = 1.0;
      const auto raw = codec::decode(data, rule.length, raw_field);
      if (!raw) {
        found.refusal = "field " + item.name + " of " + rule.name + " cannot be read";
        found.values.clear();
        return found;
      }
      const bool unknown = item.invalid && *raw == *item.invalid;
      const double value = (*raw - item.zero) * item.scale;
      found.values.push_back(
        {item.name, unknown ? std::numeric_limits<double>::quiet_NaN() : value});
      if (item.range) {
        found.values.push_back({item.name + "_range", *item.range});
      }
    }
    return found;
  }
  return found;
}

}  // namespace rover_can_boards
