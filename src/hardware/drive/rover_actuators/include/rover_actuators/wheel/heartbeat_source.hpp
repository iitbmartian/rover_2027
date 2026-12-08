// The two random numbers each wheel board is asked to add up. No ROS.
#pragma once

#include <cstddef>
#include <cstdint>
#include <random>
#include <utility>

namespace rover_actuators
{

// Example:
//   HeartbeatSource source(252, std::random_device{}());
//   source.next();
//   const auto [first, second] = source.of(3);  // the numbers of the fourth board
class HeartbeatSource
{
public:
  HeartbeatSource(int value_max, uint32_t seed);

  void next();  // new random numbers, 0 to value_max

  // The numbers of board `wheel`: each board gets its own, so a reply cannot be another's.
  std::pair<double, double> of(std::size_t wheel) const;

private:
  std::mt19937 random_;
  std::uniform_int_distribution<int> any_;
  int first_ = 0;
  int second_ = 0;
};

}  // namespace rover_actuators
