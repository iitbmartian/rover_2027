#include "rover_localization_base/wheel_velocity.hpp"

#include <algorithm>
#include <cmath>

namespace rover_localization_base
{

std::string noise_mode_problem(double mean, double stddev)
{
  if (!std::isfinite(mean) || !std::isfinite(stddev)) {
    return "mean and stddev must be finite, got mean " + std::to_string(mean) + ", stddev " +
           std::to_string(stddev);
  }
  if (stddev < 0.0) {
    return "stddev must not be negative, got " + std::to_string(stddev);
  }
  return "";
}

WheelVelocity::WheelVelocity(
  unsigned seed, double variance_floor, double max_speed, double steer_variance_floor)
: rng_(seed), variance_floor_(variance_floor), max_speed_(max_speed),
  steer_variance_floor_(steer_variance_floor)
{
}

std::string WheelVelocity::set_noise_mode(bool on, double mean, double stddev)
{
  if (!on) {
    noise_mode_.reset();
    return "";
  }
  const auto why = noise_mode_problem(mean, stddev);
  if (why.empty()) {
    noise_mode_ = {{mean, stddev}};
  }
  return why;
}

double WheelVelocity::gauss(double mean, double stddev)
{
  if (!(stddev > 0.0) || !std::isfinite(stddev)) {
    return mean;
  }
  return std::normal_distribution<double>(mean, stddev)(rng_);
}

WheelStep WheelVelocity::step(
  double drive_rate, double steer_angle, double radius, double noise_mean, double noise_stddev,
  double steer_noise_stddev)
{
  steer_angle += gauss(0.0, steer_noise_stddev);
  double speed, speed_stddev;
  if (noise_mode_) {
    speed_stddev = (*noise_mode_)[1];
    speed = std::clamp(gauss((*noise_mode_)[0], speed_stddev), -max_speed_, max_speed_);
  } else {
    speed = (drive_rate + gauss(noise_mean, noise_stddev)) * radius;
    speed_stddev = noise_stddev * radius;
  }
  const double cos = std::cos(steer_angle), sin = std::sin(steer_angle);
  const double along = speed_stddev * speed_stddev;
  const double across =
    speed * speed * (steer_noise_stddev * steer_noise_stddev + steer_variance_floor_);
  return {
    speed * cos, speed * sin, along * cos * cos + across * sin * sin + variance_floor_,
    along * sin * sin + across * cos * cos + variance_floor_, (along - across) * cos * sin};
}

std::array<double, 36> twist_covariance(
  double var_x, double var_y, double cov_xy, double vz_variance)
{
  std::array<double, 36> cov{};
  cov[0] = var_x;
  cov[7] = var_y;
  cov[1] = cov[6] = cov_xy;
  cov[14] = vz_variance;
  cov[21] = cov[28] = cov[35] = 1e3;
  return cov;
}

}  // namespace rover_localization_base
