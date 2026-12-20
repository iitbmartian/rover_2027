// The real-time priority of a thread. No ROS. Linux only.
#pragma once

namespace rover_can_bus
{

// SCHED_FIFO for the calling thread, the priority clamped to what the system allows. False if not
// allowed.
//
// Example:
//   if (priority > 0 && !set_realtime_priority(priority)) {warn("running at normal priority");}
bool set_realtime_priority(int priority);

}  // namespace rover_can_bus
