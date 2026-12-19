#include "rover_aekf_paper/estimator.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>

namespace rover_aekf_paper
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
  std::vector<Source> sources, std::shared_ptr<AdaptationLaw> law,
  const std::vector<double> & q_rate,
  const std::vector<double> & p0, bool planar, double gate_probability, double max_trace)
: sources_(std::move(sources)), law_(std::move(law)),
  core_(p0, planar, gate_probability, max_trace)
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
  q0_rate_ = q_rate_;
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
  if (!r_.count(name)) {
    Eigen::VectorXd start(variance.size());
    for (int i = 0; i < variance.size(); ++i) {
      const bool good = std::isfinite(variance(i)) && variance(i) > 0.0;
      start(i) = good ? variance(i) : source.default_variance;
    }
    r_[name] = r0_[name] = Eigen::MatrixXd(start.asDiagonal());
  }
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
    last_dt_ = dt;
  }
  const UpdateInfo info = core_.update(source, z, r_[name]);
  if (info.gated) {
    ++gated_[name];
    return false;
  }
  ++count_[name];
  r_[name] = law_->adapt_r(info, r_[name], r0_[name]);
  if (last_dt_ > 0.0) {
    const Vec q_step = law_->adapt_q(
      info, core_.last_f, core_.previous_posterior, q_rate_ * last_dt_, last_dt_,
      q0_rate_ * last_dt_);
    q_rate_ = q_step / last_dt_;
  }
  return true;
}

std::pair<Vec, Mat> Estimator::state_at(double stamp) const
{
  if (!time_) {
    return {core_.x, core_.P};
  }
  EkfCore ahead = core_;
  const double dt = stamp - *time_;
  if (dt > 0.0) {
    ahead.predict(dt, q_rate_ * dt);
  }
  return {ahead.x, ahead.P};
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

std::string list(const Eigen::VectorXd & values)
{
  std::string out = "[";
  for (int i = 0; i < values.size(); ++i) {
    out += (i ? ", " : "") + text(values(i));
  }
  return out + "]";
}

}  // namespace

std::vector<std::pair<std::string, std::string>> Estimator::report() const
{
  std::vector<std::pair<std::string, std::string>> out = {
    {"out_of_order", std::to_string(out_of_order_)},
    {"covariance_resets", std::to_string(core_.resets)},
    {"refused_corrections", std::to_string(core_.skipped)}};
  for (const auto & source : sources_) {
    out.emplace_back(source.name + ".updates", std::to_string(count_.at(source.name)));
    out.emplace_back(source.name + ".gated", std::to_string(gated_.at(source.name)));
    const auto r = r_.find(source.name);
    if (r != r_.end()) {
      out.emplace_back(source.name + ".r", list(r->second.diagonal()));
    }
  }
  out.emplace_back("q_rate", list(q_rate_));
  return out;
}

}  // namespace rover_aekf_paper
