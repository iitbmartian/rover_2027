#include "rover_aekf/sage_husa.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace rover_aekf
{

double weight(double forgetting, int count)
{
  return (1.0 - forgetting) / (1.0 - std::pow(forgetting, count + 1));
}

Eigen::MatrixXd condition(
  const Eigen::MatrixXd & estimate_in, const Eigen::MatrixXd & previous,
  const Eigen::VectorXd & low, const Eigen::VectorXd & high, double ratio, bool diagonal_only)
{
  if (!estimate_in.allFinite()) {
    return previous;
  }
  const Eigen::MatrixXd estimate = symmetric(estimate_in);
  const Eigen::VectorXd own = previous.diagonal();
  Eigen::VectorXd diagonal = estimate.diagonal();
  for (int i = 0; i < diagonal.size(); ++i) {
    const double moved = std::clamp(diagonal(i), own(i) / ratio, own(i) * ratio);
    diagonal(i) = std::clamp(moved, low(i), high(i));
  }
  if (diagonal_only) {
    return Eigen::MatrixXd(diagonal.asDiagonal());
  }
  Eigen::MatrixXd out = estimate;
  out.diagonal() = diagonal;
  const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eigen(out);
  const double floor = low.minCoeff();
  const Eigen::VectorXd values = eigen.eigenvalues().cwiseMax(floor);
  return symmetric(eigen.eigenvectors() * values.asDiagonal() * eigen.eigenvectors().transpose());
}

SageHusa::SageHusa(const Adaptation & settings)
: s_(settings)
{
  if (!(0.0 < s_.forgetting && s_.forgetting < 1.0)) {
    throw std::invalid_argument(
      "forgetting must be between 0 and 1, got " + std::to_string(s_.forgetting));
  }
}

Eigen::MatrixXd SageHusa::adapt_r(
  const UpdateInfo & info, const Eigen::MatrixXd & r, const Eigen::MatrixXd & r0)
{
  const int count = r_count_[info.source->name]++;
  if (!s_.adapt_r || count < s_.warmup_updates) {
    return r;
  }
  const Eigen::MatrixXd h = info.source->selection();
  const double d = weight(s_.forgetting, count);
  const Eigen::MatrixXd raw = info.innovation * info.innovation.transpose();
  const Eigen::MatrixXd estimate = (1.0 - d) * r + d * (raw - h * info.prior * h.transpose());
  const Eigen::VectorXd own = r0.diagonal();
  const Eigen::VectorXd low = (own / s_.r_ratio_bound).cwiseMax(s_.r_floor);
  return condition(estimate, r, low, own * s_.r_ratio_bound, s_.max_change_ratio, s_.diagonal_only);
}

Vec SageHusa::adapt_q(
  const UpdateInfo & info, const Mat & f, const Mat & previous_posterior, const Vec & q_step,
  double dt, const Vec & q0_step)
{
  const int count = q_count_++;
  if (!s_.adapt_q || count < s_.warmup_updates || !(0.0 < dt && dt <= s_.max_dt)) {
    return q_step;
  }
  std::vector<int> active;
  for (int i = 0; i < N; ++i) {
    if (q_step(i) > 0.0) {
      active.push_back(i);
    }
  }
  const int n = static_cast<int>(active.size());
  const Eigen::MatrixXd k = *info.gain;
  const Eigen::VectorXd & e = info.innovation;
  const Mat evidence = k * e * e.transpose() * k.transpose() + info.posterior -
    f * previous_posterior * f.transpose();
  const double d = weight(s_.forgetting, count);
  const Mat estimate = (1.0 - d) * Mat(q_step.asDiagonal()) + d * evidence;
  Eigen::MatrixXd sub(n, n), prev = Eigen::MatrixXd::Zero(n, n);
  Eigen::VectorXd low(n), high(n);
  for (int a = 0; a < n; ++a) {
    for (int b = 0; b < n; ++b) {
      sub(a, b) = estimate(active[a], active[b]);
    }
    prev(a, a) = q_step(active[a]);
    low(a) = std::max(q0_step(active[a]) / s_.q_ratio_bound, s_.q_floor * dt);
    high(a) = q0_step(active[a]) * s_.q_ratio_bound;
  }
  const Eigen::MatrixXd out = condition(sub, prev, low, high, s_.max_change_ratio, true);
  Vec result = Vec::Zero();
  for (int a = 0; a < n; ++a) {
    result(active[a]) = out(a, a);
  }
  return result;
}

}  // namespace rover_aekf
