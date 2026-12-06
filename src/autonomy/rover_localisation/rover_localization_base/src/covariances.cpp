#include "rover_localization_base/gps_covariance.hpp"
#include "rover_localization_base/imu_covariance.hpp"

namespace rover_localization_base
{

Covariance3 diagonal(double x, double y, double z)
{
  return {x, 0.0, 0.0, 0.0, y, 0.0, 0.0, 0.0, z};
}

Covariance3 orientation_covariance(const Covariance3 & received, const Covariance3 & replacement)
{
  return received[0] == kNoOrientation ? received : replacement;
}

std::pair<std::array<double, 9>, int> position_covariance(
  const std::array<double, 9> & received, int kind, double horizontal, double vertical)
{
  if (kind != kCovarianceUnknown) {
    return {received, kind};
  }
  return {
    {horizontal, 0.0, 0.0, 0.0, horizontal, 0.0, 0.0, 0.0, vertical}, kCovarianceDiagonalKnown};
}

}  // namespace rover_localization_base
