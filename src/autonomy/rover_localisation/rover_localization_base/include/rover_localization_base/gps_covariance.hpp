// The covariance the GPS conversion is given when the source sends none. No ROS.
//
// The simulator's GPS, like some receivers, leaves the covariance of its NavSatFix empty and says it
// is unknown. A filter would read those zeros as an exact position.
#pragma once

#include <array>
#include <utility>

namespace rover_localization_base
{

constexpr int kCovarianceUnknown = 0;  // NavSatFix.COVARIANCE_TYPE_UNKNOWN
constexpr int kCovarianceDiagonalKnown = 2;

// The received covariance and its type, or the given variances when the type is unknown.
std::pair<std::array<double, 9>, int> position_covariance(
  const std::array<double, 9> & received, int kind, double horizontal, double vertical);

}  // namespace rover_localization_base
