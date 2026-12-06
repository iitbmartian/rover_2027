#include "rover_aekf_paper/ekf_core.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

#include "rover_localization_base/angles.hpp"
#include "rover_localization_base/chi_square.hpp"

namespace rover_aekf_paper
{

namespace
{

constexpr double kMaxCondition = 1e12;  // of S, beyond it the inverse is noise

using rover_localization_base::wrap;

void wrap_angles(Vec & x)
{
  for (int i : kAngles) {
    x(i) = wrap(x(i));
  }
}

}  // namespace

Eigen::MatrixXd Source::selection() const
{
  Eigen::MatrixXd h = Eigen::MatrixXd::Zero(size(), N);
  for (int row = 0; row < size(); ++row) {
    h(row, states[row]) = 1.0;
  }
  return h;
}

Eigen::MatrixXd symmetric(const Eigen::MatrixXd & m)
{
  return 0.5 * (m + m.transpose());
}

EkfCore::EkfCore(
  const std::vector<double> & p0_diag, bool planar, double gate_probability, double max_trace)
: planar_(planar), gate_probability_(gate_probability), max_trace_(max_trace)
{
  if (static_cast<int>(p0_diag.size()) != N) {
    throw std::invalid_argument(
      "p0_diag needs " + std::to_string(N) + " values, got " + std::to_string(p0_diag.size()));
  }
  p0_ = Mat::Zero();
  for (int i = 0; i < N; ++i) {
    p0_(i, i) = p0_diag[i];
  }
  x = Vec::Zero();
  P = p0_;
  last_f = Mat::Identity();
  previous_posterior = P;
  flatten();
}

double EkfCore::threshold(int size)
{
  if (gate_probability_ >= 1.0) {
    return std::numeric_limits<double>::infinity();
  }
  auto found = gates_.find(size);
  if (found == gates_.end()) {
    found = gates_.emplace(
      size, rover_localization_base::chi_square_quantile(gate_probability_, size)).first;
  }
  return found->second;
}

Mat EkfCore::predict(double dt, const Vec & q_step)
{
  previous_posterior = P;
  const Mat f = jacobian(x, dt);
  x = propagate(x, dt);
  wrap_angles(x);
  P = symmetric(f * P * f.transpose() + Mat(q_step.asDiagonal()));
  last_f = f;
  flatten();
  guard();
  return f;
}

UpdateInfo EkfCore::update(
  const Source & source, const Eigen::VectorXd & z, const Eigen::MatrixXd & r)
{
  const Eigen::MatrixXd h = source.selection();
  Eigen::VectorXd innovation = z - h * x;
  for (int row = 0; row < source.size(); ++row) {
    if (is_angle(source.states[row])) {
      innovation(row) = wrap(innovation(row));
    }
  }
  const Mat prior = P;
  const Eigen::MatrixXd s = symmetric(h * prior * h.transpose() + r);
  UpdateInfo info{&source, innovation, std::nullopt, s, std::nullopt, prior, prior,
    std::numeric_limits<double>::quiet_NaN(), true};
  bool usable = s.allFinite() && innovation.allFinite();
  if (usable) {
    const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eigen(s, Eigen::EigenvaluesOnly);
    const Eigen::VectorXd values = eigen.eigenvalues();
    usable = values(0) > 0.0 && values(values.size() - 1) / values(0) < kMaxCondition;
  }
  if (!usable) {
    ++skipped;
    return info;
  }
  const Eigen::MatrixXd s_inverse = s.inverse();
  const double distance = innovation.dot(s_inverse * innovation);
  info.mahalanobis = distance;
  if (distance > threshold(source.size())) {
    return info;
  }
  const Eigen::MatrixXd gain = prior * h.transpose() * s_inverse;
  x = x + gain * innovation;
  wrap_angles(x);
  const Mat i_kh = Mat::Identity() - gain * h;
  P = symmetric(i_kh * prior * i_kh.transpose() + gain * r * gain.transpose());  // Joseph form
  flatten();
  guard();
  Eigen::VectorXd residual = z - h * x;
  for (int row = 0; row < source.size(); ++row) {
    if (is_angle(source.states[row])) {
      residual(row) = wrap(residual(row));
    }
  }
  info.residual = residual;
  info.gain = gain;
  info.posterior = P;
  info.gated = false;
  return info;
}

void EkfCore::flatten()
{
  // In two_d_mode the height, roll, pitch and their rates stay at zero.
  if (!planar_) {
    return;
  }
  for (int i : kPlanar) {
    x(i) = 0.0;
    P.row(i).setZero();
    P.col(i).setZero();
  }
}

void EkfCore::guard()
{
  // Start the covariance again when it is not finite or has grown beyond all use.
  for (int i = 0; i < N; ++i) {
    if (!std::isfinite(x(i))) {
      x(i) = 0.0;
    }
  }
  if (!P.allFinite() || P.trace() > max_trace_) {
    P = p0_;
    ++resets;
    flatten();
  }
}

}  // namespace rover_aekf_paper
