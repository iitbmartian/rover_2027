// The covariances the filter is given for the IMU, in place of the ones the source sends.
#pragma once

#include <array>

namespace rover_localization_base
{

using Covariance3 = std::array<double, 9>;

// sensor_msgs/Imu: the first element of the orientation covariance of an IMU without orientation.
constexpr double kNoOrientation = -1.0;

Covariance3 diagonal(double x, double y, double z);

// The replacement, unless the IMU says it has no orientation, which has to stay said.
Covariance3 orientation_covariance(const Covariance3 & received, const Covariance3 & replacement);

}  // namespace rover_localization_base
