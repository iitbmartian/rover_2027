// How a frame for a board is sent: its kind, and the safe frame that stands in when its command
// stops. Read from the board classes, used by the send queue and the watchdog. No ROS.
#pragma once

#include "rover_can_bus/frame/frame.hpp"

namespace rover_can_bus
{

// command: the newest of each id wins. event: every one, in order. stop: goes first.
enum class Kind {kCommand, kEvent, kStop};

// Example: zero PWM for the wheel motors, also sent before any command arrived.
//   SafeRule rule{zero_pwm_frame, true};
struct SafeRule
{
  Frame safe;            // sent when the command of this id stops, e.g. zero PWM
  bool at_start = true;  // also sent before any command arrived; false: only after the id was used
};

}  // namespace rover_can_bus
