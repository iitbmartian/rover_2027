// The values of a message that a source measures, by state name, with their variances.
// Plain numbers in, so that the node only reads the fields of its messages. No ROS.
#pragma once

#include <Eigen/Dense>

#include <array>
#include <map>
#include <optional>
#include <string>
#include <utility>

#include "rover_aekf_paper/ekf_core.hpp"

namespace rover_aekf_paper
{

using Values = std::map<std::string, std::pair<double, double>>;  // state -> (value, variance)

// The sensor_msgs/Imu first covariance element of an IMU without orientation.
constexpr double kNoOrientation = -1.0;

// (z, variance) of the states of `source`, or nothing when the message lacks one of them.
std::optional<std::pair<Eigen::VectorXd, Eigen::VectorXd>> pick(
  const Source & source, const Values & values);

// From the twist of a wheel's Odometry: linear (x, y, z) and the 36 covariance values.
Values wheel_values(
  const std::array<double, 3> & linear,
  const std::array<double, 36> & covariance);
// From the twist of mobility/wheel_odom: the yaw rate.
Values body_values(double angular_z, const std::array<double, 36> & covariance);
// From the twist of mobility/wheel_odom used as the only input: vx, vy and the yaw rate.
Values odometry_values(
  double linear_x, double linear_y, double angular_z, const std::array<double, 36> & covariance);
// From an Imu. An IMU without orientation (first covariance element -1) gives the rates only.
Values imu_values(
  const std::array<double, 4> & quaternion, const std::array<double, 9> & orientation_covariance,
  const std::array<double, 3> & rates, const std::array<double, 9> & rate_covariance);
// From the pose of odometry/gps: position (x, y, z) and the 36 pose covariance values.
Values gps_values(
  const std::array<double, 3> & position,
  const std::array<double, 36> & covariance);

}  // namespace rover_aekf_paper
