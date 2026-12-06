// Fit one rigid body velocity (vx, vy, yaw rate) to the four wheel velocities. No ROS.
//
// A single wheel cannot tell a turn from a translation. Each contact point of a rigid body moves at
//   vx_i = vx - w * y_i,   vy_i = vy + w * x_i
// which gives eight equations in three unknowns, solved by least squares.
#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "rover_localization_base/geometry.hpp"

namespace rover_localization_base
{

constexpr double kMaxSampleAge = 0.1;  // s, older samples are lost input

struct Sample
{
  double vx, vy, var_x, var_y;
  double stamp;  // s, from the message
  double received;  // s, node clock
};

struct BodyVelocity
{
  double vx, vy, wz;
  std::array<double, 36> covariance;  // twist covariance, row-major
  size_t newest;  // the wheel whose stamp the result carries
};

class BodyFit
{
public:
  BodyFit(const std::array<Station, 4> & stations, double max_sample_age = kMaxSampleAge);

  void add(size_t wheel, const Sample & sample);
  // Wheels with nothing received in the last max_sample_age, in wheel order.
  std::vector<size_t> silent(double now) const;
  // The body velocity, or nothing without new and recent data from every wheel.
  std::optional<BodyVelocity> step(double now);

private:
  double max_sample_age_;
  Eigen::Matrix<double, 8, 3> a_;
  Eigen::Matrix<double, 3, 8> pinv_;
  Eigen::Matrix3d unit_cov_;
  std::array<std::optional<Sample>, 4> samples_;
  bool new_ = false;
};

}  // namespace rover_localization_base
