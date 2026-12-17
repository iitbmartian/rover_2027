#include "rover_can_bus/can_bus/threads/realtime_priority.hpp"

#include <pthread.h>
#include <sched.h>

#include <algorithm>

namespace rover_can_bus
{

bool set_realtime_priority(int priority)
{
  sched_param param{};
  param.sched_priority = std::clamp(
    priority, sched_get_priority_min(SCHED_FIFO), sched_get_priority_max(SCHED_FIFO));
  return pthread_setschedparam(pthread_self(), SCHED_FIFO, &param) == 0;
}

}  // namespace rover_can_bus
