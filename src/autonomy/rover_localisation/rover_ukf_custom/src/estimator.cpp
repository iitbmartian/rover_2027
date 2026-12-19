#include "rover_ukf_custom/estimator.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rover_ukf_custom
{

std::vector<int> named_states(const std::vector<std::string> & names, const std::string & where)
{
  const auto & all = state_names();
  std::vector<int> out;
  std::string unknown;
  for (const auto & name : names) {
    const auto it = std::find(all.begin(), all.end(), name);
    if (it == all.end()) {
      unknown += (unknown.empty() ? "" : ", ") + name;
    } else {
      out.push_back(static_cast<int>(it - all.begin()));
    }
  }
  if (!unknown.empty()) {
    throw std::invalid_argument(where + ": unknown states [" + unknown + "]");
  }
  return out;
}

std::vector<Source> build_sources(
  const SourceSpec & wheels, const SourceSpec & body_yaw, const std::optional<SourceSpec> & imu,
  const std::optional<SourceSpec> & gps)
{
  auto make = [](const std::string & name, const std::vector<std::string> & states,
    double variance) {
      return Source{name, named_states(states, name), variance};
    };
  std::vector<Source> sources;
  for (const char * wheel : {"fl", "fr", "rl", "rr"}) {
    sources.push_back(make(std::string("wheel_") + wheel, wheels.states, wheels.default_variance));
  }
  sources.push_back(make("body_yaw", body_yaw.states, body_yaw.default_variance));
  if (imu) {
    std::vector<std::string> orientation, rates;
    for (const auto & n : imu->states) {
      (n.rfind("v", 0) == 0 ? rates : orientation).push_back(n);
    }
    if (!orientation.empty()) {
      sources.push_back(make("imu_orientation", orientation, imu->default_variance));
    }
    if (!rates.empty()) {
      sources.push_back(make("imu_rates", rates, imu->default_variance));
    }
  }
  if (gps) {
    sources.push_back(make("gps", gps->states, gps->default_variance));
  }
  return sources;
}

Estimator::Estimator(
  std::vector<Source> sources, const std::vector<double> & q_rate, const std::vector<double> & p0,
  const CoreSettings & core)
: sources_(std::move(sources)),
  core_(p0, core.planar, core.gate_probability, core.max_trace, core.alpha, core.beta, core.kappa)
{
  bool good = static_cast<int>(q_rate.size()) == N;
  for (double v : q_rate) {
    good = good && std::isfinite(v) && v >= 0.0;
  }
  if (!good) {
    throw std::invalid_argument(
      "process noise needs " + std::to_string(N) + " values, finite and not negative");
  }
  for (int i = 0; i < N; ++i) {
    q_rate_(i) = q_rate[i];
  }
  for (size_t i = 0; i < sources_.size(); ++i) {
    index_[sources_[i].name] = i;
    count_[sources_[i].name] = 0;
    gated_[sources_[i].name] = 0;
  }
}

bool Estimator::process(
  const std::string & name, const Eigen::VectorXd & z, const Eigen::VectorXd & variance,
  double stamp)
{
  const Source & source = sources_.at(index_.at(name));
  if (!z.allFinite() || !std::isfinite(stamp)) {
    return false;
  }
  if (!time_) {
    time_ = stamp;
  }
  const double dt = stamp - *time_;
  if (dt < 0.0) {
    ++out_of_order_;
    return false;
  }
  if (dt > 0.0) {
    core_.predict(dt, q_rate_ * dt);
    time_ = stamp;
  }
  Eigen::VectorXd used(variance.size());
  for (int i = 0; i < variance.size(); ++i) {
    const bool good = std::isfinite(variance(i)) && variance(i) > 0.0;
    used(i) = good ? variance(i) : source.default_variance;
  }
  if (core_.update(source, z, Eigen::MatrixXd(used.asDiagonal())).gated) {
    ++gated_[name];
    return false;
  }
  ++count_[name];
  return true;
}

std::pair<Vec, Mat> Estimator::state_at(double stamp) const
{
  if (!time_ || stamp <= *time_) {
    return {core_.x, core_.P};
  }
  UkfCore ahead = core_;
  ahead.predict(stamp - *time_, q_rate_ * (stamp - *time_));
  return {ahead.x, ahead.P};
}

std::vector<std::pair<std::string, std::string>> Estimator::report() const
{
  std::vector<std::pair<std::string, std::string>> out = {
    {"out_of_order", std::to_string(out_of_order_)},
    {"covariance_resets", std::to_string(core_.resets)},
    {"covariance_repairs", std::to_string(core_.repairs)},
    {"refused_corrections", std::to_string(core_.skipped)}};
  for (const auto & source : sources_) {
    out.emplace_back(source.name + ".updates", std::to_string(count_.at(source.name)));
    out.emplace_back(source.name + ".gated", std::to_string(gated_.at(source.name)));
  }
  return out;
}

}  // namespace rover_ukf_custom
