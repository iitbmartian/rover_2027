// Command values to frame bytes, by the tx rules of a class.
#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "rover_can_boards/codec/frame_rules.hpp"
#include "rover_can_bus/codec/codec.hpp"

namespace rover_can_boards
{

// One frame to send.
struct EncodedFrame
{
  std::string name;
  uint8_t type = 0;
  uint8_t length = 0;
  rover_can_bus::codec::Data data{};
};

// What one command gave. A refused command gives no frame at all and says why.
struct Encoding
{
  std::vector<EncodedFrame> frames;
  std::string refusal;
};

// Frames in the order of the rules. A frame goes out when every command field it reads is set; a
// frame none of whose fields is set stays out. A frame with only some set refuses the command,
// unless every one of those is 0 and the rule has safe bytes: then these go out, so a stop needs no
// value for what it leaves as it is (a servo). A frame whose values are all duties (unit
// "duty"), set and 0, is a stop too. A value that does not fit its field refuses the command, and
// is never wrapped. The counters of the frames advance only when the command is accepted, and safe
// bytes take no number.
//
// Example:
//   FrameEncoder encoder(rules);   // the tx FrameRules of a class
//   const Encoding sent = encoder.encode(
//     [](const std::string & name) -> std::optional<double> {
//       return name == "motor1.duty" ? std::optional<double>(0.5) : std::nullopt;});
class FrameEncoder
{
public:
  // The value of a command field by name; empty when it is not set.
  using Lookup = std::function<std::optional<double>(const std::string &)>;

  explicit FrameEncoder(std::vector<FrameRule> rules);

  Encoding encode(const Lookup & value);

private:
  std::vector<FrameRule> rules_;
  std::vector<int> counters_;  // the next number of each rule's counter
};

}  // namespace rover_can_boards
