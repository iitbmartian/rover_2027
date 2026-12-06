#include "rover_histogram_filter/velocity.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace rover_histogram_filter
{

VelocityFusion::VelocityFusion(double timeout, double variance_floor, double smoothing_time)
: timeout_(timeout), variance_floor_(variance_floor), smoothing_time_(smoothing_time)
{
  if (timeout <= 0.0 || variance_floor < 0.0 || smoothing_time < 0.0) {
    throw std::invalid_argument(
      "timeout must be above 0, variance_floor and smoothing_time not below 0");
  }
}

bool VelocityFusion::update(
  const std::string & sensor, double stamp, const AxisValues & values, double default_variance)
{
  AxisValues kept;
  for (const auto & [axis, pair] : values) {
    if ((axis != "vx" && axis != "vy" && axis != "vyaw") || !std::isfinite(pair.first)) {
      continue;
    }
    const bool usable = std::isfinite(pair.second) && pair.second > 0.0;
    kept[axis] = {pair.first, usable ? pair.second : default_variance};
  }
  if (kept.empty() || !std::isfinite(stamp)) {
    return false;
  }
  const auto previous = latest_.find(sensor);
  if (previous != latest_.end() && smoothing_time_ > 0.0) {
    kept = smoothed(previous->second.first, previous->second.second, stamp, kept);
  }
  latest_[sensor] = {stamp, kept};
  return true;
}

AxisValues VelocityFusion::smoothed(
  double before, const AxisValues & old, double stamp, const AxisValues & values) const
{
  // The new readings blended into the smoothed ones, exponentially over `smoothing_time`.
  const double weight = 1.0 - std::exp(-std::max(stamp - before, 0.0) / smoothing_time_);
  AxisValues out = values;
  for (const auto & [axis, pair] : values) {
    const auto found = old.find(axis);
    if (found != old.end()) {
      const auto [v0, var0] = found->second;
      out[axis] = {
        v0 + weight * (pair.first - v0),
        (1.0 - weight) * (1.0 - weight) * var0 + weight * weight * pair.second};
    }
  }
  return out;
}

Velocity VelocityFusion::fused(double now) const
{
  std::map<std::string, std::array<double, 2>> total = {
    {"vx", {0.0, 0.0}}, {"vy", {0.0, 0.0}}, {"vyaw", {0.0, 0.0}}};
  int fresh = 0;
  for (const auto & [sensor, entry] : latest_) {
    (void)sensor;
    const double age = now - entry.first;
    if (!(-timeout_ <= age && age <= timeout_)) {
      continue;
    }
    ++fresh;
    for (const auto & [axis, pair] : entry.second) {
      const double weight = 1.0 / std::max(pair.second, kMinVariance);
      total[axis][0] += pair.first * weight;
      total[axis][1] += weight;
    }
  }
  auto axis = [&](const std::string & name) {
      const auto [numerator, weight] = total[name];
      if (weight == 0.0) {
        return std::pair<double, double>{0.0, 0.0};
      }
      return std::pair<double, double>{numerator / weight, std::max(1.0 / weight, variance_floor_)};
    };
  const auto [vx, var_x] = axis("vx");
  const auto [vy, var_y] = axis("vy");
  const auto [vyaw, var_yaw] = axis("vyaw");
  return {vx, vy, vyaw, 0.5 * (var_x + var_y), var_yaw, fresh};
}

}  // namespace rover_histogram_filter
