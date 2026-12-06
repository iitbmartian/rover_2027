#include "rover_ukf_custom/ukf_core.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

#include "rover_localization_base/angles.hpp"
#include "rover_localization_base/chi_square.hpp"

namespace rover_ukf_custom
{

namespace
{

constexpr double kMaxCondition = 1e12;  // of S, beyond it the inverse is noise
constexpr double kEigenvalueFloor = 1e-12;  // of a repaired covariance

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

SigmaWeights weights(int n, double alpha, double beta, double kappa)
{
  if (!(std::isfinite(alpha) && std::isfinite(beta) && std::isfinite(kappa) && alpha > 0.0 &&
    n + kappa > 0.0))
  {
    throw std::invalid_argument(
      "alpha " + std::to_string(alpha) + " and kappa " + std::to_string(kappa) +
      " give no sigma points for " + std::to_string(n) + " states");
  }
  const double spread = alpha * alpha * (n + kappa);
  const double lambda = spread - n;
  SigmaWeights w{spread, Eigen::VectorXd::Constant(2 * n + 1, 0.5 / spread), {}};
  w.mean(0) = lambda / spread;
  w.covariance = w.mean;
  w.covariance(0) += 1.0 - alpha * alpha + beta;
  return w;
}

std::pair<Eigen::MatrixXd, bool> square_root(const Eigen::MatrixXd & m)
{
  if (m.allFinite()) {
    const Eigen::LLT<Eigen::MatrixXd> llt(m);
    if (llt.info() == Eigen::Success) {
      return {llt.matrixL(), false};
    }
  }
  const Eigen::MatrixXd s = symmetric(m);
  if (!s.allFinite()) {
    return {Eigen::MatrixXd::Identity(m.rows(), m.cols()) * std::sqrt(kEigenvalueFloor), true};
  }
  const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eigen(s);
  const Eigen::VectorXd roots = eigen.eigenvalues().cwiseMax(kEigenvalueFloor).cwiseSqrt();
  return {eigen.eigenvectors() * roots.asDiagonal(), true};
}

UkfCore::UkfCore(
  const std::vector<double> & p0_diag, bool planar, double gate_probability, double max_trace,
  double alpha, double beta, double kappa)
: gate_probability_(gate_probability), max_trace_(max_trace)
{
  if (static_cast<int>(p0_diag.size()) != N) {
    throw std::invalid_argument(
      "p0_diag needs " + std::to_string(N) + " values, got " + std::to_string(p0_diag.size()));
  }
  p0_ = Mat::Zero();
  for (int i = 0; i < N; ++i) {
    if (!std::isfinite(p0_diag[i]) || p0_diag[i] <= 0.0) {
      throw std::invalid_argument("p0_diag values must be finite and above zero");
    }
    p0_(i, i) = p0_diag[i];
  }
  x = Vec::Zero();
  P = p0_;
  // the states that get sigma points: held states have no variance to spread
  for (int i = 0; i < N; ++i) {
    bool planar_state = false;
    for (int s : kPlanar) {
      planar_state = planar_state || s == i;
    }
    (planar && planar_state ? held_ : free_).push_back(i);
  }
  weights_ = weights(static_cast<int>(free_.size()), alpha, beta, kappa);
  hold();
}

double UkfCore::threshold(int size)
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

void UkfCore::predict(double dt, const Vec & q_step)
{
  const int n = static_cast<int>(free_.size());
  Eigen::VectorXd mean(n);
  Eigen::MatrixXd sub(n, n);
  for (int a = 0; a < n; ++a) {
    mean(a) = x(free_[a]);
    for (int b = 0; b < n; ++b) {
      sub(a, b) = P(free_[a], free_[b]);
    }
  }
  const auto move = [&](const Eigen::MatrixXd & parts) {
      Eigen::MatrixXd moved(parts.rows(), n);
      for (int row = 0; row < parts.rows(); ++row) {
        Vec full = Vec::Zero();
        for (int a = 0; a < n; ++a) {
          full(free_[a]) = parts(row, a);
        }
        const Vec out = propagate(full, dt);
        for (int a = 0; a < n; ++a) {
          moved(row, a) = out(free_[a]);
        }
      }
      return moved;
    };
  const auto result = unscented_prediction(mean, sub, move, weights_);
  repairs += result.repaired ? 1 : 0;
  for (int a = 0; a < n; ++a) {
    x(free_[a]) = result.mean(a);
    for (int b = 0; b < n; ++b) {
      P(free_[a], free_[b]) = result.covariance(a, b);
    }
    P(free_[a], free_[a]) += q_step(free_[a]);
  }
  finish();
}

UpdateInfo UkfCore::update(
  const Source & source, const Eigen::VectorXd & z, const Eigen::MatrixXd & r)
{
  const Eigen::MatrixXd h = source.selection();
  Eigen::VectorXd innovation = z - h * x;
  for (int row = 0; row < source.size(); ++row) {
    if (is_angle(source.states[row])) {
      innovation(row) = wrap(innovation(row));
    }
  }
  const Eigen::MatrixXd s = symmetric(h * P * h.transpose() + r);
  bool usable = innovation.allFinite() && s.allFinite();
  if (usable) {
    const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eigen(s, Eigen::EigenvaluesOnly);
    const Eigen::VectorXd values = eigen.eigenvalues();
    usable = values(0) > 0.0 && values(values.size() - 1) / values(0) < kMaxCondition;
  }
  if (!usable) {
    ++skipped;
    return {innovation, std::numeric_limits<double>::quiet_NaN(), true};
  }
  const Eigen::MatrixXd s_inverse = s.inverse();
  const double distance = innovation.dot(s_inverse * innovation);
  if (distance > threshold(source.size())) {
    return {innovation, distance, true};
  }
  const Eigen::MatrixXd gain = P * h.transpose() * s_inverse;
  x = x + gain * innovation;
  const Mat i_kh = Mat::Identity() - gain * h;
  P = i_kh * P * i_kh.transpose() + gain * r * gain.transpose();
  finish();
  return {innovation, distance, false};
}

void UkfCore::hold()
{
  // In two_d_mode the height, roll, pitch and their rates stay at zero.
  for (int i : held_) {
    x(i) = 0.0;
    P.row(i).setZero();
    P.col(i).setZero();
  }
}

void UkfCore::finish()
{
  // Wrap, symmetrise and hold, and start again what is no longer a number or of use.
  if (!x.allFinite()) {
    for (int i = 0; i < N; ++i) {
      if (!std::isfinite(x(i))) {
        x(i) = 0.0;
      }
    }
    P = p0_;
    ++resets;
  }
  wrap_angles(x);
  P = symmetric(P);
  if (!P.allFinite() || P.trace() > max_trace_) {
    P = p0_;
    ++resets;
  }
  hold();
}

}  // namespace rover_ukf_custom
