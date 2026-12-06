#include "rover_localization_base/body_fit.hpp"

#include <algorithm>
#include <cmath>

namespace rover_localization_base
{

BodyFit::BodyFit(const std::array<Station, 4> & stations, double max_sample_age)
: max_sample_age_(max_sample_age)
{
  for (size_t i = 0; i < 4; ++i) {
    a_.row(2 * i) << 1.0, 0.0, -stations[i].y;
    a_.row(2 * i + 1) << 0.0, 1.0, stations[i].x;
  }
  const Eigen::Matrix3d normal = a_.transpose() * a_;
  unit_cov_ = normal.inverse();
  pinv_ = unit_cov_ * a_.transpose();
}

void BodyFit::add(size_t wheel, const Sample & sample)
{
  samples_[wheel] = sample;
  new_ = true;
}

std::vector<size_t> BodyFit::silent(double now) const
{
  std::vector<size_t> out;
  for (size_t w = 0; w < 4; ++w) {
    if (!samples_[w]) {
      out.push_back(w);
      continue;
    }
    const double age = now - samples_[w]->received;
    if (!(0.0 <= age && age <= max_sample_age_)) {
      out.push_back(w);
    }
  }
  return out;
}

std::optional<BodyVelocity> BodyFit::step(double now)
{
  if (!new_ || !silent(now).empty()) {
    return std::nullopt;
  }
  double lowest = samples_[0]->stamp, highest = lowest, worst = 0.0;
  size_t newest = 0;
  Eigen::Matrix<double, 8, 1> measured;
  for (size_t w = 0; w < 4; ++w) {
    const Sample & s = *samples_[w];
    lowest = std::min(lowest, s.stamp);
    if (s.stamp > highest) {
      highest = s.stamp;
      newest = w;
    }
    worst = std::max({worst, s.var_x, s.var_y});
    measured(2 * w) = s.vx;
    measured(2 * w + 1) = s.vy;
  }
  if (highest - lowest > max_sample_age_) {
    return std::nullopt;
  }
  const Eigen::Vector3d solution = pinv_ * measured;
  if (!solution.allFinite()) {
    return std::nullopt;
  }
  new_ = false;
  const Eigen::Matrix3d cov = unit_cov_ * worst;
  BodyVelocity out{solution(0), solution(1), solution(2), {}, newest};
  out.covariance[0] = cov(0, 0);
  out.covariance[7] = cov(1, 1);
  out.covariance[35] = cov(2, 2);
  out.covariance[14] = out.covariance[21] = out.covariance[28] = 1e3;  // not observed
  return out;
}

}  // namespace rover_localization_base
