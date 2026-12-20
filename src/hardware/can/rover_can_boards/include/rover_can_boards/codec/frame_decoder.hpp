// Frame bytes to message field values, by the rx rules of a class.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "rover_can_boards/codec/frame_rules.hpp"
#include "rover_can_bus/codec/codec.hpp"

namespace rover_can_boards
{

// One decoded field: the message field and its value after the field's zero and scale. A field
// whose raw value is its invalid marker is NaN. A field with a range also gives `<name>_range`.
struct DecodedValue
{
  std::string name;
  double value = 0.0;
};

// What one frame gave.
struct Decoding
{
  bool listed = false;               // the type is one of the rules
  std::string frame;                 // its name, when listed
  std::string refusal;               // why a listed frame was not read, empty when it was
  std::vector<DecodedValue> values;
};

// Example:
//   FrameDecoder decoder(rules);   // the rx FrameRules of a class
//   const Decoding found = decoder.take(4, data, 8);
//   // found.values[0].name == "motor2.current", found.values[0].value == 1.25
class FrameDecoder
{
public:
  explicit FrameDecoder(std::vector<FrameRule> rules);

  // A frame shorter than its rule is refused; a longer one is read as the rule's length.
  Decoding take(uint8_t type, const rover_can_bus::codec::Data & data, int length) const;

private:
  std::vector<FrameRule> rules_;
};

}  // namespace rover_can_boards
