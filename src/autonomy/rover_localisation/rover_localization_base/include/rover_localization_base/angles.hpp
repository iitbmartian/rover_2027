// Angles and quaternions, ZYX (roll, pitch, yaw). No ROS.
#pragma once

#include <array>

namespace rover_localization_base
{

constexpr double kPi = 3.14159265358979323846;

// An angle in [-pi, pi).
double wrap(double angle);

struct Rpy
{
  double roll, pitch, yaw;
};

// x, y, z, w of a unit quaternion.
using Quaternion = std::array<double, 4>;

Rpy rpy_from_quaternion(double x, double y, double z, double w);
Quaternion quaternion_from_rpy(double roll, double pitch, double yaw);

}  // namespace rover_localization_base
