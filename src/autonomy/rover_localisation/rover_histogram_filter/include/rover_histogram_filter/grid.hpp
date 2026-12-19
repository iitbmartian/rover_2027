// A grid (histogram) Bayes filter over x, y and yaw. No ROS, no clock, time is passed in.
//
// The belief is an array [yaw, y, x] that sums to 1, over a window of the world that follows the
// rover, so a position that drifts without end never leaves it. Cell (i, j) of slice k has its
// centre at (origin_x + j res, origin_y + i res), slice k is the yaw k * 2 pi / bins - pi.
//
// - predict: every yaw slice is moved by the rotated velocity times dt and the process noise is a
//   Gaussian blur. A move smaller than a cell is not applied by interpolation, which would blur the
//   belief by itself and far more than the real noise, it is collected and applied once it is a
//   whole cell. The same holds for the blur. The error of the mean is below half a cell.
// - correct: the belief is multiplied by the likelihood p(z | x) of the measurement and normalized.
//   Only a position and a yaw measurement exist. A velocity has no likelihood over the state, it is
//   the input of predict, so with neither the belief only spreads.
// - guards: a belief that is not finite or has lost all its mass starts again from a wide prior
//   around the last mean, the mass that leaves the window is counted, and the window is re-centred.
#pragma once

#include <Eigen/Dense>

#include <array>
#include <vector>

namespace rover_histogram_filter
{

struct GridSettings
{
  double resolution = 0.1;  // m per cell
  double half_size = 4.0;  // m, the window is 2 half_size wide
  int yaw_bins = 36;
  double position_noise = 0.05;  // m per sqrt(s), of the model, on top of the velocity noise
  double yaw_noise = 0.02;  // rad per sqrt(s)
  double start_position_sigma = 0.05;  // m
  double start_yaw_sigma = 0.05;  // rad
  double recenter_fraction = 0.5;  // of half_size, how far the mean may go before the window moves
  double reset_sigma = 1.0;  // m, of the prior after a reset
  // share of a flat likelihood, so an outlier cannot kill the belief
  double likelihood_floor = 1e-3;
};

struct Mean
{
  double x, y, yaw;
};

class HistogramFilter
{
public:
  explicit HistogramFilter(
    const GridSettings & settings = GridSettings(), double x = 0.0, double y = 0.0,
    double yaw = 0.0);

  // Move the belief by the body velocity (vx, vy, wz) for dt seconds. var_velocity and var_rate are
  // the variances of the velocity measurement, they spread the belief like the noise of the model.
  bool predict(
    double vx, double vy, double wz, double dt, double var_velocity = 0.0, double var_rate = 0.0);
  // Multiply by the Gaussian likelihood of a position measurement.
  bool correct_position(double x, double y, double var_x, double var_y);
  // Multiply by the Gaussian likelihood of a yaw measurement, wrapped.
  bool correct_yaw(double yaw, double var);

  Mean mean() const;
  // The 3 x 3 covariance of (x, y, yaw), the yaw as the deviation from its circular mean.
  Eigen::Matrix3d covariance() const;
  // The belief summed over the yaw, [y, x] row-major, and the (x, y) of its first cell.
  std::vector<double> marginal() const;

  int cells() const {return cells_;}
  double origin_x() const {return origin_x_;}
  double origin_y() const {return origin_y_;}
  const std::vector<double> & belief() const {return belief_;}
  const GridSettings & settings() const {return s_;}

  double mass_lost = 0.0;  // summed over the steps, as a share of the belief
  int resets = 0;
  int corrections = 0;
  int skipped = 0;

private:
  size_t at(int k, int i, int j) const {return (static_cast<size_t>(k) * cells_ + i) * cells_ + j;}
  void start(double x, double y, double yaw, double sigma, double yaw_sigma);
  void blur();
  void normalize(bool count_loss = true);
  void reset();
  void recenter();
  Mean mean_safe() const;
  void shift_all(int dy, int dx);

  GridSettings s_;
  int cells_;
  double yaw_step_;
  std::vector<double> yaws_;
  double origin_x_ = 0.0, origin_y_ = 0.0;
  std::vector<std::array<double, 2>> acc_;  // per slice, the move not yet applied, in metres
  double yaw_acc_ = 0.0;
  std::array<double, 2> blur_var_ = {0.0, 0.0};  // m^2 and rad^2 not yet applied
  std::vector<double> belief_, scratch_;
};

// An angle in [-pi, pi).
double wrap_angle(double angle);

}  // namespace rover_histogram_filter
