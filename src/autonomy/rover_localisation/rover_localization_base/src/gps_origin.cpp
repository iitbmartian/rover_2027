#include "rover_localization_base/gps_origin.hpp"

#include <cmath>
#include <stdexcept>

namespace rover_localization_base
{

namespace
{

// A longitude in [-180, 180).
double wrap_degrees(double degrees)
{
  double r = std::fmod(degrees + 180.0, 360.0);
  if (r < 0.0) {
    r += 360.0;
  }
  return r - 180.0;
}

}  // namespace

OriginAverage::OriginAverage(int count)
: count_(count), done_(count == 1)
{
  if (count < 1) {
    throw std::invalid_argument("origin_fixes must be at least 1, got " + std::to_string(count));
  }
}

std::optional<std::array<double, 3>> OriginAverage::add(
  double latitude, double longitude, double altitude, bool usable)
{
  if (done_ || !usable || !std::isfinite(latitude) || !std::isfinite(longitude) ||
    !std::isfinite(altitude))
  {
    return std::nullopt;
  }
  fixes_.push_back({latitude, longitude, altitude});
  if (static_cast<int>(fixes_.size()) < count_) {
    return std::nullopt;
  }
  done_ = true;
  const double first = fixes_.front()[1];
  double lat = 0.0, east = 0.0, alt = 0.0;
  for (const auto & f : fixes_) {
    lat += f[0];
    // longitude as differences from the first, so that +-180 degrees does not average to 0
    east += wrap_degrees(f[1] - first);
    alt += f[2];
  }
  const double n = count_;
  return std::array<double, 3>{lat / n, wrap_degrees(first + east / n), alt / n};
}

}  // namespace rover_localization_base
