// An unscented Kalman filter written for the rover: prediction through sigma points, with guards.
//
// Prediction: 2n+1 sigma points of the states that are not held (scaled unscented transform), each
// moved by the motion model, give the mean and covariance. The angles are not wrapped while the
// points are spread and moved, so their mean and differences are ordinary ones, only the result is
// wrapped.
//
// Correction: every measurement here is a direct reading of some states, so h is linear, and for a
// linear h the unscented transform gives exactly the Kalman equations. They are used as such, in
// the Joseph form, which keeps P positive.
//
// Guards, because a covariance that stops being positive definite turns a UKF into not a number: P
// is made symmetric after every step, a square root that fails is repaired by clipping the
// eigenvalues (and counted), a measurement that is not finite, an outlier or one with a singular S
// is refused, and a state or covariance that is not finite, or has grown beyond use, is started
// again. No ROS.
#pragma once

#include <map>
#include <string>
#include <utility>
#include <vector>

#include "rover_ukf_custom/model.hpp"

namespace rover_ukf_custom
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

// What one correction produced. `gated` is true when it was refused.
struct UpdateInfo
{
  Eigen::VectorXd innovation;
  double mahalanobis;
  bool gated;
};

Eigen::MatrixXd symmetric(const Eigen::MatrixXd & m);

struct SigmaWeights
{
  double spread;  // n + lambda
  Eigen::VectorXd mean, covariance;  // 2n+1 weights each
};

// Throws for an alpha and kappa that give no sigma points.
SigmaWeights weights(int n, double alpha, double beta, double kappa);

// (L with L L' = m, whether m had to be repaired to have one).
std::pair<Eigen::MatrixXd, bool> square_root(const Eigen::MatrixXd & m);

struct Prediction
{
  Eigen::VectorXd mean;
  Eigen::MatrixXd covariance;
  bool repaired;
};

// The mean and covariance of f(X) for X with mean x and covariance p. f takes the sigma points as
// rows and returns them moved.
template<typename F>
Prediction unscented_prediction(
  const Eigen::VectorXd & x, const Eigen::MatrixXd & p, F f, const SigmaWeights & w);

class UkfCore
{
public:
  UkfCore(
    const std::vector<double> & p0_diag, bool planar = true, double gate_probability = 1.0,
    double max_trace = 1e6, double alpha = 1.0, double beta = 2.0, double kappa = 0.0);

  double threshold(int size);
  // Move the state dt seconds on. q_step is the 12 values of the noise of this step.
  void predict(double dt, const Vec & q_step);
  UpdateInfo update(const Source & source, const Eigen::VectorXd & z, const Eigen::MatrixXd & r);

  Vec x;
  Mat P;
  int resets = 0;
  int repairs = 0;  // square roots that needed the covariance repaired
  int skipped = 0;  // corrections refused for an S that cannot be inverted

private:
  void hold();
  void finish();

  Mat p0_;
  std::vector<int> free_, held_;
  SigmaWeights weights_;
  double gate_probability_, max_trace_;
  std::map<int, double> gates_;
};

template<typename F>
Prediction unscented_prediction(
  const Eigen::VectorXd & x, const Eigen::MatrixXd & p, F f, const SigmaWeights & w)
{
  const int n = static_cast<int>(x.size());
  auto [root, repaired] = square_root(w.spread * p);
  Eigen::MatrixXd points(2 * n + 1, n);
  points.row(0) = x.transpose();
  for (int i = 0; i < n; ++i) {
    points.row(1 + i) = x.transpose() + root.col(i).transpose();
    points.row(1 + n + i) = x.transpose() - root.col(i).transpose();
  }
  const Eigen::MatrixXd moved = f(points);
  // about the middle point, which keeps the sum exact when the weights are large
  const Eigen::RowVectorXd first = moved.row(0);
  Eigen::RowVectorXd mean = first;
  for (int i = 0; i < moved.rows(); ++i) {
    mean += w.mean(i) * (moved.row(i) - first);
  }
  Eigen::MatrixXd covariance = Eigen::MatrixXd::Zero(n, n);
  for (int i = 0; i < moved.rows(); ++i) {
    const Eigen::VectorXd d = (moved.row(i) - mean).transpose();
    covariance += w.covariance(i) * d * d.transpose();
  }
  return {mean.transpose(), symmetric(covariance), repaired};
}

}  // namespace rover_ukf_custom
