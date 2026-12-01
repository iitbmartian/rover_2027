#include "rover_gazebo/rocker_coupler.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace rover_gazebo
{

std::string value_problem(const std::string & name, double value)
{
  // NaN passes a plain "< 0" test, so finiteness is checked on its own
  if (std::isfinite(value) && value >= 0.0) {
    return "";
  }
  return "parameter " + name + " must be finite and not negative, got " + std::to_string(value);
}

RockerCoupler::RockerCoupler(std::vector<Constraint> constraints)
: constraints_(std::move(constraints)) {}

void RockerCoupler::capture(const Values & pos)
{
  std::vector<double> rest;
  for (const auto & c : constraints_) {
    rest.push_back(pos[c.a] - c.ratio * pos[c.b]);
  }
  rest_ = rest;
}

void RockerCoupler::set_rest_to_zero()
{
  rest_ = std::vector<double>(constraints_.size(), 0.0);
}

Values RockerCoupler::velocities(const Values & vel, double tau, double dt)
{
  // once per joint per step: a joint in two constraints must not be filtered twice
  if (tau <= 0.0) {
    return vel;
  }
  const double alpha = dt / (tau + dt);
  if (!filter_started_) {
    filtered_ = vel;
    filter_started_ = true;
  }
  for (std::size_t i = 0; i < kJoints; ++i) {
    filtered_[i] += alpha * (vel[i] - filtered_[i]);
  }
  return filtered_;
}

Values RockerCoupler::step(
  const Values & pos, const Values & vel_in, double dt, const Gains & g)
{
  const Values vel = velocities(vel_in, g.velocity_filter_tau, dt);
  Values torque{};
  for (std::size_t i = 0; i < constraints_.size(); ++i) {
    const auto & c = constraints_[i];
    const double error = (pos[c.a] - c.ratio * pos[c.b]) - (*rest_)[i];
    const double rate = vel[c.a] - c.ratio * vel[c.b];
    const double gain = g.stiffness * error + g.damping * rate;
    torque[c.a] -= gain;
    torque[c.b] += gain * c.ratio;
  }
  const double max_delta = g.max_torque_rate * dt;
  for (std::size_t i = 0; i < kJoints; ++i) {
    const double wanted = std::clamp(torque[i], -g.max_torque, g.max_torque);
    prev_torque_[i] += std::clamp(wanted - prev_torque_[i], -max_delta, max_delta);
  }
  return prev_torque_;
}

}  // namespace rover_gazebo
