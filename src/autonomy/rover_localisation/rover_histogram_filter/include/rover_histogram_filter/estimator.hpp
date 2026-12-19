// The histogram filter with its velocity input and counters, what a node would otherwise hold.
//
// Time is passed in. Velocity sensors, GPS and yaw arrive as messages come, step() moves the belief
// forward to a time. No ROS.
#pragma once

#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "rover_histogram_filter/grid.hpp"
#include "rover_histogram_filter/velocity.hpp"

namespace rover_histogram_filter
{

// variance given in the covariance to what the filter does not estimate
constexpr double kTiny = 1e-6;

struct State
{
  double x, y, yaw, roll, pitch;
  double vx, vy, vyaw;  // in the body frame
  Eigen::Matrix3d pose_covariance;  // x y yaw
  double velocity_variance_xy, velocity_variance_yaw;
};

class Localizer
{
public:
  Localizer(
    HistogramFilter grid, VelocityFusion fusion, double max_dt = 0.5, bool yaw_absolute = false,
    double default_yaw_variance = 0.05);

  bool velocity(
    const std::string & sensor, double stamp, const AxisValues & values, double default_variance);
  // The tilt of the IMU. Its yaw corrects the belief only when yaw_absolute is on.
  bool attitude(double roll, double pitch, double yaw, double yaw_variance, double stamp);
  // A position fix. False when it was not usable.
  bool gps(double stamp, double x, double y, double var_x, double var_y, double default_variance);
  // Move the belief to `now` with the fused velocity. False if nothing was predicted.
  bool step(double now);
  State state() const;
  // Counters as text, for /diagnostics. The seconds since a correction is left out until there is
  // one.
  std::vector<std::pair<std::string, std::string>> report(std::optional<double> now) const;
  bool dead_reckoning() const {return grid.corrections == 0;}

  HistogramFilter grid;

private:
  void corrected(bool done, double stamp);

  VelocityFusion fusion_;
  double max_dt_;
  bool yaw_absolute_;
  double default_yaw_variance_;
  std::optional<double> time_;
  double roll_ = 0.0, pitch_ = 0.0;
  std::optional<Velocity> last_velocity_;
  std::optional<double> last_correction_;
  int long_gaps_ = 0;
  int refused_ = 0;
};

}  // namespace rover_histogram_filter
