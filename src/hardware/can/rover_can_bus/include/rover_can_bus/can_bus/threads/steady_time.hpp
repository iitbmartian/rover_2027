// The steady clock in nanoseconds, and seconds as nanoseconds. No ROS.
#pragma once

#include <chrono>
#include <cstdint>

namespace rover_can_bus
{

// Nanoseconds on the steady clock: the time of the node, not the wall clock.
inline int64_t steady_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

inline int64_t to_ns(double seconds) {return static_cast<int64_t>(seconds * 1e9);}

}  // namespace rover_can_bus
