#include "rover_aekf_paper/paper_law.hpp"

#include <algorithm>
#include <stdexcept>
#include <vector>

namespace rover_aekf_paper
{

Eigen::MatrixXd hold(
  const Eigen::MatrixXd & estimate_in, const Eigen::MatrixXd & previous,
  const Eigen::VectorXd & floor,
  bool diagonal_only)
{
  if (!estimate_in.allFinite()) {
    return previous;
  }
  const Eigen::MatrixXd estimate = symmetric(estimate_in);
  if (diagonal_only) {
    return Eigen::MatrixXd(estimate.diagonal().cwiseMax(floor).asDiagonal());
  }
  const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eigen(estimate);
  const Eigen::VectorXd values = eigen.eigenvalues().cwiseMax(std::max(floor.minCoeff(), 0.0));
  return symmetric(eigen.eigenvectors() * values.asDiagonal() * eigen.eigenvectors().transpose());
}

PaperLaw::PaperLaw(const Adaptation & settings)
: s_(settings)
{
  if (!(0.0 <= s_.alpha && s_.alpha < 1.0)) {
    throw std::invalid_argument(
      "alpha must be from 0 to below 1, got " + std::to_string(s_.alpha));
  }
}

Eigen::MatrixXd PaperLaw::adapt_r(
  const UpdateInfo & info, const Eigen::MatrixXd & r, const Eigen::MatrixXd & r0)
{
  if (!s_.adapt_r || !info.residual) {
    return r;
  }
  const Eigen::MatrixXd h = info.source->selection();
  const Eigen::VectorXd & e = *info.residual;
  const Eigen::MatrixXd estimate =
    s_.alpha * r + (1.0 - s_.alpha) * (e * e.transpose() + h * info.prior * h.transpose());
  return hold(estimate, r, s_.r_min_ratio * r0.diagonal(), s_.diagonal_only);
}

Vec PaperLaw::adapt_q(
  const UpdateInfo & info, const Mat &, const Mat &, const Vec & q_step, double dt,
  const Vec & q0_step)
{
  if (!s_.adapt_q || !(0.0 < dt && dt <= s_.max_dt)) {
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
  const Eigen::VectorXd & d = info.innovation;
  const Mat estimate = s_.alpha * Mat(q_step.asDiagonal()) +
    (1.0 - s_.alpha) * (k * d * d.transpose() * k.transpose());
  Eigen::MatrixXd sub(n, n), prev = Eigen::MatrixXd::Zero(n, n);
  Eigen::VectorXd floor(n);
  for (int a = 0; a < n; ++a) {
    for (int b = 0; b < n; ++b) {
      sub(a, b) = estimate(active[a], active[b]);
    }
    prev(a, a) = q_step(active[a]);
    floor(a) = s_.q_min_ratio * q0_step(active[a]);
  }
  const Eigen::MatrixXd out = hold(sub, prev, floor, true);
  Vec result = Vec::Zero();
  for (int a = 0; a < n; ++a) {
    result(active[a]) = out(a, a);
  }
  return result;
}

}  // namespace rover_aekf_paper
