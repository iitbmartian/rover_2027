// OpenCall: a request dropped after its time limit.
#include "rover_can_bus/can_supervisor/links/open_call.hpp"

#include <utility>

namespace rover_can_bus::supervisor
{

OpenCall::OpenCall(double limit)
: limit_(limit)
{
}

void OpenCall::start(int64_t call, double now, Lapse on_lapse)
{
  call_ = call;
  since_ = now;
  on_lapse_ = std::move(on_lapse);
}

bool OpenCall::finish(int64_t call)
{
  if (!call_ || *call_ != call) {
    return false;
  }
  call_.reset();
  return true;
}

bool OpenCall::expire(double now)
{
  if (!call_ || now - since_ <= limit_) {
    return false;
  }
  const int64_t late = *call_;
  const Lapse on_lapse = on_lapse_;
  call_.reset();
  if (on_lapse) {
    on_lapse(late);
  }
  return true;
}

}  // namespace rover_can_bus::supervisor
