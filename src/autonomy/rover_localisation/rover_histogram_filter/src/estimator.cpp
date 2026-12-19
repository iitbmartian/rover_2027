#include "rover_histogram_filter/estimator.hpp"

#include <cmath>
#include <sstream>

namespace rover_histogram_filter
{

Localizer::Localizer(
  HistogramFilter g, VelocityFusion fusion, double max_dt, bool yaw_absolute,
  double default_yaw_variance)
: grid(std::move(g)), fusion_(std::move(fusion)), max_dt_(max_dt), yaw_absolute_(yaw_absolute),
  default_yaw_variance_(default_yaw_variance)
{
}

bool Localizer::velocity(
  const std::string & sensor, double stamp, const AxisValues & values, double default_variance)
{
  return fusion_.update(sensor, stamp, values, default_variance);
}

bool Localizer::attitude(double roll, double pitch, double yaw, double yaw_variance, double stamp)
{
  if (!std::isfinite(roll) || !std::isfinite(pitch)) {
    ++refused_;
    return false;
  }
  roll_ = roll;
  pitch_ = pitch;
  if (!yaw_absolute_) {
    return true;
  }
  const double variance = yaw_variance > 0.0 ? yaw_variance : default_yaw_variance_;
  const bool done = grid.correct_yaw(yaw, variance);
  corrected(done, stamp);
  return done;
}

bool Localizer::gps(
  double stamp, double x, double y, double var_x, double var_y, double default_variance)
{
  var_x = std::isfinite(var_x) && var_x > 0.0 ? var_x : default_variance;
  var_y = std::isfinite(var_y) && var_y > 0.0 ? var_y : default_variance;
  const bool done = grid.correct_position(x, y, var_x, var_y);
  corrected(done, stamp);
  return done;
}

void Localizer::corrected(bool done, double stamp)
{
  if (done) {
    last_correction_ = stamp;
  } else {
    ++refused_;
  }
}

bool Localizer::step(double now)
{
  if (!std::isfinite(now)) {
    return false;
  }
  if (!time_) {
    time_ = now;
    return false;
  }
  const double dt = now - *time_;
  if (dt <= 0.0) {
    return false;
  }
  time_ = now;
  if (dt > max_dt_) {
    ++long_gaps_;  // a pause of the process, the velocity of it is not known
    return false;
  }
  const Velocity v = fusion_.fused(now);
  last_velocity_ = v;
  return grid.predict(v.vx, v.vy, v.vyaw, dt, v.var_xy, v.var_yaw);
}

State Localizer::state() const
{
  const Mean m = grid.mean();
  const Velocity v = last_velocity_.value_or(Velocity{});
  return {m.x, m.y, wrap_angle(m.yaw), roll_, pitch_, v.vx, v.vy, v.vyaw, grid.covariance(),
    v.var_xy, v.var_yaw};
}

namespace
{

std::string text(double value)
{
  std::ostringstream out;
  out.precision(12);
  out << value;
  return out.str();
}

}  // namespace

std::vector<std::pair<std::string, std::string>> Localizer::report(std::optional<double> now) const
{
  std::vector<std::pair<std::string, std::string>> out = {
    {"corrections", std::to_string(grid.corrections)},
    {"dead_reckoning", dead_reckoning() ? "True" : "False"},
    {"seconds_since_correction",
      last_correction_ && now ? text(*now - *last_correction_) : "None"},
    {"mass_lost", text(grid.mass_lost)},
    {"resets", std::to_string(grid.resets)},
    {"skipped_steps", std::to_string(grid.skipped)},
    {"long_gaps", std::to_string(long_gaps_)},
    {"refused", std::to_string(refused_)},
    {"velocity_sources", std::to_string(last_velocity_ ? last_velocity_->sources : 0)}};
  return out;
}

}  // namespace rover_histogram_filter
