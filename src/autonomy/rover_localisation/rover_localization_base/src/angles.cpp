#include "rover_localization_base/angles.hpp"

#include <algorithm>
#include <cmath>

namespace rover_localization_base
{

double wrap(double angle)
{
  const double two_pi = 2.0 * kPi;
  double r = std::fmod(angle + kPi, two_pi);
  if (r < 0.0) {
    r += two_pi;
  }
  return r - kPi;
}

Rpy rpy_from_quaternion(double x, double y, double z, double w)
{
  const double roll = std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
  const double pitch = std::asin(std::clamp(2.0 * (w * y - z * x), -1.0, 1.0));
  const double yaw = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
  return {roll, pitch, yaw};
}

Quaternion quaternion_from_rpy(double roll, double pitch, double yaw)
{
  const double cr = std::cos(roll / 2), sr = std::sin(roll / 2);
  const double cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
  const double cy = std::cos(yaw / 2), sy = std::sin(yaw / 2);
  return {
    sr * cp * cy - cr * sp * sy,
    cr * sp * cy + sr * cp * sy,
    cr * cp * sy - sr * sp * cy,
    cr * cp * cy + sr * sp * sy};
}

}  // namespace rover_localization_base
