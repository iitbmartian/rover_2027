// One wheel's velocity in the body frame, from its drive rate and steering angle. No ROS.
//
// Noise can be added to the reading, or the drive rate replaced by noise, to test a filter.
#pragma once

#include <array>
#include <optional>
#include <random>
#include <string>

namespace rover_localization_base
{

// (m/s)^2 reported even with no injected noise, because the wheels still slip and scrub
constexpr double kVelocityVarianceFloor = 0.01;
// rad^2 of error in the steering angle even with no injected noise
constexpr double kSteerVarianceFloor = 0.0;
// A ground vehicle does not move along its own z axis. Fusing vz = 0 holds the 3D filter's height.
constexpr double kVzVariance = 0.01;
constexpr double kNoiseModeMaxSpeed = 2.0;  // m/s, limit on the speed drawn in noise mode

// What is wrong with the values of a noise mode request, or an empty text.
std::string noise_mode_problem(double mean, double stddev);

struct WheelStep
{
  double vx, vy, var_x, var_y, cov_xy;  // m/s and (m/s)^2
};

class WheelVelocity
{
public:
  explicit WheelVelocity(
    unsigned seed = std::random_device{}(), double variance_floor = kVelocityVarianceFloor,
    double max_speed = kNoiseModeMaxSpeed, double steer_variance_floor = kSteerVarianceFloor);

  // The reason the request was refused, or an empty text. Switching off is never refused.
  std::string set_noise_mode(bool on, double mean, double stddev);

  // Rates and noise are in rad/s, the angle in rad. The velocity is v = speed * (cos a, sin a). An
  // error in the speed moves it along the wheel, an error in the angle across it, so to first order
  //   var_x = var_speed cos^2 a + speed^2 var_angle sin^2 a + floor, and so on.
  WheelStep step(
    double drive_rate, double steer_angle, double radius, double noise_mean, double noise_stddev,
    double steer_noise_stddev);

private:
  double gauss(double mean, double stddev);

  std::mt19937 rng_;
  double variance_floor_, max_speed_, steer_variance_floor_;
  std::optional<std::array<double, 2>> noise_mode_;  // mean, stddev in m/s
};

// The 6 x 6 row-major covariance of a wheel: vx and vy measured, vz zero, no rotation.
std::array<double, 36> twist_covariance(
  double var_x, double var_y, double cov_xy = 0.0, double vz_variance = kVzVariance);

}  // namespace rover_localization_base
