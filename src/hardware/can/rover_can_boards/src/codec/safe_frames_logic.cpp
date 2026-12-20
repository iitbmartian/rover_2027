#include "rover_can_boards/codec/safe_frames.hpp"

#include <string>
#include <vector>

namespace rover_can_boards
{

SafeFrames::SafeFrames(const std::vector<FrameRule> & rules)
: rules_(rules)
{
  for (const FrameRule & rule : rules_) {
    used_[rule.name] = false;
  }
}

void SafeFrames::sent(const std::string & frame)
{
  used_[frame] = true;
  for (const FrameRule & rule : rules_) {
    if (rule.name == frame) {
      for (const std::string & stopped : rule.cancels) {
        used_[stopped] = false;
      }
    }
  }
}

std::vector<EncodedFrame> SafeFrames::due() const
{
  std::vector<EncodedFrame> frames;
  for (const FrameRule & rule : rules_) {
    if (rule.safe.empty() || (!rule.at_start && !used_.at(rule.name))) {
      continue;
    }
    EncodedFrame frame;
    frame.name = rule.name;
    frame.type = rule.type;
    frame.length = static_cast<uint8_t>(rule.length);
    for (std::size_t i = 0; i < rule.safe.size() && i < frame.data.size(); ++i) {
      frame.data[i] = static_cast<uint8_t>(rule.safe[i]);
    }
    frames.push_back(frame);
  }
  return frames;
}

}  // namespace rover_can_boards
