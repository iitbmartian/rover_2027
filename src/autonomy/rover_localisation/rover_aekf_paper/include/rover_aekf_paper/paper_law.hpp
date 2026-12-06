// The adaptive laws of Akhlaghi, Zhou and Huang, "Adaptive Adjustment of Noise Covariance in Kalman
// Filter for Dynamic State Estimation" (arXiv 1702.00884), Eq. 11 and Eq. 15.
//
// With the innovation d = z - h(x-), the residual e = z - h(x+), the gain K and the constant alpha
// (0.3 in the paper):
//
//   R_k = alpha R_{k-1} + (1 - alpha) (e e^T + H P- H^T)
//   Q_k = alpha Q_{k-1} + (1 - alpha) (K d d^T K^T)
//
// Both are sums of positive semi-definite terms, so nothing is subtracted. The order of the paper
// (its Fig. 1) is kept: predict with Q_{k-1}, correct with R_{k-1}, then update R and Q.
//
// Two things the paper leaves open, both settings of `adaptation`:
// - K d d^T K^T has low rank and is small when the filter is right, so Q falls and the filter stops
//   listening: the law runs after every accepted measurement, five or six per time step, and with 0
//   Q was at its floor within a second. `q_min_ratio` keeps each Q above that fraction of where it
//   started, and 0 gives the law exactly as written.
// - The same holds for R. A state a sensor always reads as 0 (the wheel vz) has a residual of 0, R
//   falls towards 0, the filter trusts that sensor without limit and S becomes singular.
//   `r_min_ratio` holds R above that fraction of its start, and 0 is the paper.
// - Fig. 1 of the paper draws R_k before the gain, which needs the posterior: the gain uses R_{k-1}.
// Only the two laws are taken from the paper, the rover model is the one of rover_aekf.
#pragma once

#include "rover_aekf_paper/estimator.hpp"

namespace rover_aekf_paper
{

struct Adaptation
{
  double alpha = 0.3;  // weight of the old value, 0 <= alpha < 1 (the paper uses 0.3)
  bool adapt_r = true;
  bool adapt_q = true;
  bool diagonal_only = true;  // keep only the variances, false keeps the covariances
  double r_min_ratio = 0.01;  // R stays above this fraction of its start, 0 is the paper
  double q_min_ratio = 0.1;  // Q stays above this fraction of its start in each element
  double max_dt = 1.0;  // s, a longer gap in the data freezes the adaptation of that update
};

// The estimate held above `floor` (one per diagonal element), or `previous` when not finite.
Eigen::MatrixXd hold(
  const Eigen::MatrixXd & estimate, const Eigen::MatrixXd & previous, const Eigen::VectorXd & floor,
  bool diagonal_only);

class PaperLaw : public AdaptationLaw
{
public:
  explicit PaperLaw(const Adaptation & settings = Adaptation());

  // Eq. 11
  Eigen::MatrixXd adapt_r(
    const UpdateInfo & info, const Eigen::MatrixXd & r, const Eigen::MatrixXd & r0) override;
  // Eq. 15. A state whose noise is zero (held in two_d_mode) stays zero.
  Vec adapt_q(
    const UpdateInfo & info, const Mat & f, const Mat & previous_posterior, const Vec & q_step,
    double dt, const Vec & q0_step) override;

private:
  Adaptation s_;
};

}  // namespace rover_aekf_paper
