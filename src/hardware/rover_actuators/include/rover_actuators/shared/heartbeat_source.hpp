// The two random numbers each board of a node is asked to add up. No ROS.
#pragma once

#include <cstddef>
#include <cstdint>
#include <random>
#include <utility>

namespace rover_actuators
{

// Example: the numbers of a node with four boards, drawn anew every heartbeat:
//   HeartbeatSource source(252, std::random_device{}());
//   source.next();
//   const auto [first, second] = source.of(3);  // the numbers of the fourth board
class HeartbeatSource
{
public:
  HeartbeatSource(int value_max, uint32_t seed);

  void next();  // new random numbers, 0 to value_max

  // The numbers of the board at index `board`: each board gets its own, one more than the board
  // before it, so that a reply cannot be another's. Board 0 gets the drawn numbers.
  std::pair<double, double> of(std::size_t board) const;

private:
  std::mt19937 random_;
  std::uniform_int_distribution<int> any_;
  int first_ = 0;
  int second_ = 0;
};

}  // namespace rover_actuators
