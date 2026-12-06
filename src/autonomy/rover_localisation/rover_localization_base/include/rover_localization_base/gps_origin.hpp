// The origin of the GPS odometry from several fixes. No ROS.
//
// navsat_transform_node takes its origin from one fix, whose noise then shifts every position it
// gives for as long as it runs. So the first fixes are averaged into one, which is the first it
// gets. The rover has to stand still while they are collected.
#pragma once

#include <array>
#include <optional>
#include <vector>

namespace rover_localization_base
{

class OriginAverage
{
public:
  explicit OriginAverage(int count);

  // Nothing while collecting. Once, when the last fix is in: the mean (latitude, longitude,
  // altitude). A fix that is not usable or not a number does not count.
  std::optional<std::array<double, 3>> add(
    double latitude, double longitude, double altitude, bool usable = true);

  bool done() const {return done_;}
  int count() const {return count_;}

private:
  int count_;
  bool done_;
  std::vector<std::array<double, 3>> fixes_;
};

}  // namespace rover_localization_base
