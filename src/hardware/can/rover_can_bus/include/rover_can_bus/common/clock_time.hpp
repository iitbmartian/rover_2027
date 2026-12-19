// The clocks of the CAN nodes, in seconds or nanoseconds.
#pragma once

#include <chrono>
#include <cstdint>

namespace rover_can_bus
{

// Seconds on the steady clock: the time the monitor is given.
inline double steady_now()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// Nanoseconds since the epoch on the wall clock, as the kernel stamps frames.
inline int64_t system_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}

inline std::chrono::nanoseconds period(double s)
{
  return std::chrono::nanoseconds(static_cast<int64_t>(s * 1e9));
}

}  // namespace rover_can_bus
