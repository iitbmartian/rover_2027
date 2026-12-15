// The velocity of the rover from the sensors that give one, each value weighted by its variance.
//
// This is the input of the histogram filter's prediction, the part the EKF plays with its velocity
// states. The EKF smooths the velocity by itself, a grid has no velocity state, so each reading is
// smoothed here with a time constant: the noise of a raw yaw rate, integrated, would otherwise be a
// random walk of the heading. A sensor that has not spoken for `timeout` seconds is left out. No
// ROS.
#pragma once

#include <map>
#include <string>
#include <utility>

namespace rover_histogram_filter
{

constexpr double kMinVariance = 1e-9;

struct Velocity
{
  double vx = 0.0, vy = 0.0, vyaw = 0.0;
  double var_xy = 0.0;  // mean of the variances of vx and vy
  double var_yaw = 0.0;
  int sources = 0;  // how many sensors were fresh
};

// axis ("vx", "vy" or "vyaw") -> (value, variance)
using AxisValues = std::map<std::string, std::pair<double, double>>;

class VelocityFusion
{
public:
  explicit VelocityFusion(
    double timeout = 0.5, double variance_floor = 1e-4, double smoothing_time = 0.0);

  // Store the newest `values` of a sensor. A value that is not finite is dropped, a variance that
  // is not finite or not above 0 is replaced by `default_variance`. False when nothing was kept.
  bool update(
    const std::string & sensor, double stamp, const AxisValues & values, double default_variance);
  // The Velocity at `now`. Without a fresh sensor the rover is taken as standing.
  Velocity fused(double now) const;

private:
  AxisValues smoothed(
    double before, const AxisValues & old, double stamp,
    const AxisValues & values) const;

  double timeout_, variance_floor_, smoothing_time_;
  std::map<std::string, std::pair<double, AxisValues>> latest_;
};

}  // namespace rover_histogram_filter
