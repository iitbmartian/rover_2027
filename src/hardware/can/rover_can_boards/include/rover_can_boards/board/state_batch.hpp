// When a board node publishes its state: once per cycle of the frames the board sends together.
// No ROS.
#pragma once

#include <map>
#include <string>
#include <vector>

#include "rover_can_boards/codec/frame_rules.hpp"

namespace rover_can_boards
{

// The rx frames with the same period above 0 make a group, sent by the board in one cycle: the
// state is published once every frame of the group arrived. A frame of the group arriving again
// first, or a frame of another group or of none, publishes what is held before it is applied, so a
// lost frame costs one cycle. A frame alone in its period, with no period or unknown publishes at
// once, as each frame did before.
//
// Example (motor1_sensors and motor2_sensors every 10 ms):
//   StateBatch batch(rx_rules);
//   batch.take("motor1_sensors");                  // {false, false}: wait for motor2_sensors
//   batch.take("motor2_sensors").publish_after;    // true
//   batch.held();                                  // "motor1_sensors,motor2_sensors"
class StateBatch
{
public:
  // What to do around applying one frame to the state.
  struct Step
  {
    bool publish_before = false;  // publish the held state before this frame changes it
    bool publish_after = false;   // publish the state with this frame applied
  };

  explicit StateBatch(const std::vector<FrameRule> & rx);

  Step take(const std::string & frame);

  // The frames in the state since the last publish, in their order, joined by commas.
  std::string held() const;

private:
  // The names of the frames of the group of `frame`, empty when it is alone.
  const std::vector<std::string> & group_of(const std::string & frame) const;
  bool complete() const;

  std::map<std::string, std::vector<std::string>> groups_;  // frame -> its group, sizes above 1
  std::vector<std::string> held_;
  bool done_ = true;  // the held frames were published
};

}  // namespace rover_can_boards
