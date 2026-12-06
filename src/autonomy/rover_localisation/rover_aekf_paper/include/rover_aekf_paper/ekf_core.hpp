// An extended Kalman filter with sequential updates, and the guards a filter that adapts needs.
//
// It knows nothing of the adaptation: update() returns everything a law needs (innovation, gain, the
// covariances before and after) and the caller decides what to do with it. No ROS.
#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

#include "rover_aekf_paper/model.hpp"

namespace rover_aekf_paper
{

// One sensor: the states it measures (in order) and its variance if a message sends none.
struct Source
{
  std::string name;
  std::vector<int> states;
  double default_variance = 0.01;

  int size() const {return static_cast<int>(states.size());}
  Eigen::MatrixXd selection() const;
};

// What one correction produced, for an adaptation law. `gated` is true when it was refused.
struct UpdateInfo
{
  const Source * source;
  Eigen::VectorXd innovation;  // z - h(x-)
  std::optional<Eigen::VectorXd> residual;  // z - h(x+)
  Eigen::MatrixXd innovation_covariance;  // S = H P- H^T + R
  std::optional<Eigen::MatrixXd> gain;  // K
  Mat prior;  // P-
  Mat posterior;  // P+
  double mahalanobis;
  bool gated;
};

Eigen::MatrixXd symmetric(const Eigen::MatrixXd & m);

class EkfCore
{
public:
  EkfCore(
    const std::vector<double> & p0_diag, bool planar = true, double gate_probability = 1.0,
    double max_trace = 1e6);

  // Mahalanobis distance squared above which a measurement of `size` values is an outlier.
  double threshold(int size);
  // Move the state forward dt seconds. q_step is the 12 values of the noise of this step.
  Mat predict(double dt, const Vec & q_step);
  // Correct with a measurement z of `source`, whose noise covariance is r.
  UpdateInfo update(const Source & source, const Eigen::VectorXd & z, const Eigen::MatrixXd & r);

  Vec x;
  Mat P;
  Mat last_f;  // of the last prediction
  Mat previous_posterior;  // P+ before the last prediction
  int resets = 0;
  int skipped = 0;  // corrections refused for a covariance that is not positive definite

private:
  void flatten();
  void guard();

  Mat p0_;
  bool planar_;
  double gate_probability_, max_trace_;
  std::map<int, double> gates_;
};

}  // namespace rover_aekf_paper
