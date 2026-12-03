#include "rover_can/codec/heartbeat_logic.hpp"

namespace rover_can::codec
{

int64_t reply_sum(int64_t sum, const Field & reply)
{
  const bool is_unsigned = reply.type == Type::kUint8 || reply.type == Type::kUint16;
  if (!is_unsigned) {
    return sum;
  }
  return sum & ((int64_t{1} << (8 * size_of(reply.type))) - 1);
}

void Heartbeat::start(double now, double timeout)
{
  expected_.reset();
  previous_.reset();
  wrong_ = false;
  good_ = now;
  timeout_ = timeout;
}

void Heartbeat::sent(int64_t sum)
{
  previous_ = expected_;
  expected_ = sum;
}

void Heartbeat::reply(int64_t sum, double now)
{
  wrong_ = !(expected_ == sum || previous_ == sum);
  if (!wrong_) {
    good_ = now;
  }
}

Heartbeat::State Heartbeat::state(double now) const
{
  if (wrong_) {
    return State::kWrong;
  }
  return now - good_ > timeout_ ? State::kSilent : State::kOk;
}

}  // namespace rover_can::codec
