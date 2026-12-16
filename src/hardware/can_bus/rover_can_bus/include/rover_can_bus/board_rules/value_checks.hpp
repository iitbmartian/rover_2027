// The checks that the settings and the bus map share. No ROS. A bad value throws
// std::invalid_argument whose message starts with the parameter name.
#pragma once

#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>

namespace rover_can_bus
{

constexpr int kIdBits = 11;
constexpr int64_t kMany = 1000000;

[[noreturn]] inline void fail(const std::string & parameter, const std::string & what)
{
  throw std::invalid_argument(parameter + ": " + what);
}

inline void in_range(const std::string & parameter, int64_t value, int64_t low, int64_t high)
{
  if (value < low || value > high) {
    fail(
      parameter, std::to_string(value) + " is not in " + std::to_string(low) + " to " +
      std::to_string(high));
  }
}

inline void positive(const std::string & parameter, double value)
{
  // the upper limit keeps the conversion to nanoseconds in range
  if (!std::isfinite(value) || value <= 0.0 || value > 1e6) {
    fail(parameter, std::to_string(value) + " is not above zero (and at most 1e6)");
  }
}

}  // namespace rover_can_bus
