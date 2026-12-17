// The two random numbers a board is asked to add up. No ROS.
#pragma once

#include <cstdint>
#include <random>
#include <utility>

namespace rover_can_bus::codec
{

// Every board has its own source, so its numbers are its own. Example:
//   HeartbeatSource source(252, std::random_device{}());
//   source.next();
//   const auto [first, second] = source.numbers();
class HeartbeatSource
{
public:
  HeartbeatSource(int value_max, uint32_t seed);

  void next();  // new random numbers, 0 to value_max

  void set_value_max(int value_max);  // from the next numbers on

  std::pair<double, double> numbers() const;

private:
  std::mt19937 random_;
  std::uniform_int_distribution<int> any_;
  int first_ = 0;
  int second_ = 0;
};

}  // namespace rover_can_bus::codec
