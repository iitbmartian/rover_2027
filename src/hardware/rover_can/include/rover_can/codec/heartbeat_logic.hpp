// Whether a board answers the heartbeat: it is sent two numbers and replies with their sum. No ROS.
#pragma once

#include <cstdint>
#include <optional>

#include "rover_can/codec/codec.hpp"

namespace rover_can::codec
{

// The sum as the board can put it into the reply field: an unsigned field keeps the low bytes, as
// the firmware's uint8 or uint16 sum does. Other field types hold the whole sum.
int64_t reply_sum(int64_t sum, const Field & reply);

class Heartbeat
{
public:
  enum class State {kOk, kSilent, kWrong};

  void start(double now, double timeout);  // s; silent only after timeout without a right answer
  void sent(int64_t sum);                  // the answer now expected
  // An answer to the newest heartbeat or the one before it is right: it may be late by one.
  void reply(int64_t sum, double now);
  State state(double now) const;

private:
  std::optional<int64_t> expected_, previous_;
  double timeout_ = 0.0;
  double good_ = 0.0;  // time of the last right answer
  bool wrong_ = false;  // the last answer was wrong
};

}  // namespace rover_can::codec
