// The safe frames of a class: the frames the rules give a safe byte list.
#pragma once

#include <map>
#include <string>
#include <vector>

#include "rover_can_boards/codec/frame_encoder.hpp"
#include "rover_can_boards/codec/frame_rules.hpp"

namespace rover_can_boards
{

// A frame with `at_start: false` has its safe frame due only after the node sent that frame, and
// not after a frame that cancels it was sent since.
//
// Example:
//   SafeFrames safe(rules);   // the tx FrameRules of a class
//   safe.sent("input_vel");
//   const auto frames = safe.due();   // input_vel's safe frame, and those with at_start
class SafeFrames
{
public:
  explicit SafeFrames(const std::vector<FrameRule> & rules);

  // A frame of the rules went out.
  void sent(const std::string & frame);

  // The safe frames to send now, in the order of the rules.
  std::vector<EncodedFrame> due() const;

private:
  std::vector<FrameRule> rules_;
  std::map<std::string, bool> used_;
};

}  // namespace rover_can_boards
