// Sage-Husa adaptive estimation of the measurement noise R and the process noise Q.
//
// With the innovation e = z - h(x-), the gain K and the weight d_k = (1 - b) / (1 - b^(k+1)) of the
// newest evidence, b the forgetting factor:
//
//   R_k = (1 - d_k) R_{k-1} + d_k (e e^T - H P- H^T)
//   Q_k = (1 - d_k) Q_{k-1} + d_k (K e e^T K^T + P+ - F P+_{k-1} F^T)
//
// Both subtract a covariance, so the raw estimate can be negative or not symmetric. Every estimate
// goes through safeguards before it is used: only the diagonal is taken by default, each element
// may move by a bounded factor per update, and R and Q are held within a factor of where they
// started and above a floor, so they stay positive definite and cannot drift apart from each other.
// Nothing adapts during warm-up, after a refused update, or on a gap in the data.
#pragma once

#include <map>
#include <string>

#include "rover_aekf/estimator.hpp"

namespace rover_aekf
{

struct Adaptation
{
  double forgetting = 0.98;  // b, 0 < b < 1
  bool adapt_r = true;
  bool adapt_q = true;
  bool diagonal_only = true;
  int warmup_updates = 20;  // per quantity, before it starts to change
  double max_change_ratio = 1.5;  // per update, of each diagonal element (1 stops adaptation)
  // R stays within [R0 / bound, R0 * bound], in each diagonal element
  double r_ratio_bound = 100.0;
  double r_floor = 1e-6;
  double q_ratio_bound = 10.0;  // Q stays within [Q0 / bound, Q0 * bound], in each diagonal element
  double q_floor = 1e-6;  // smallest Q per second
  double max_dt = 1.0;  // s, a longer gap in the data freezes the adaptation of that update
};

// d_k, the weight of the newest evidence after `count` earlier ones.
double weight(double forgetting, int count);

// The estimate held to safe values, or `previous` when it is not finite. Each diagonal element
// moves by at most `ratio` from `previous` and stays within [low, high]. With diagonal_only the
// off-diagonal terms are dropped, otherwise they are kept and the eigenvalues are held above the
// smallest `low`, so that the result is positive definite.
Eigen::MatrixXd condition(
  const Eigen::MatrixXd & estimate, const Eigen::MatrixXd & previous, const Eigen::VectorXd & low,
  const Eigen::VectorXd & high, double ratio, bool diagonal_only);

class SageHusa : public AdaptationLaw
{
public:
  explicit SageHusa(const Adaptation & settings = Adaptation());

  Eigen::MatrixXd adapt_r(
    const UpdateInfo & info, const Eigen::MatrixXd & r, const Eigen::MatrixXd & r0) override;
  Vec adapt_q(
    const UpdateInfo & info, const Mat & f, const Mat & previous_posterior, const Vec & q_step,
    double dt, const Vec & q0_step) override;

private:
  Adaptation s_;
  std::map<std::string, int> r_count_;
  int q_count_ = 0;
};

}  // namespace rover_aekf
