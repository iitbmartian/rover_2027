// The estimate of the rover: the EKF core, one noise covariance per sensor, and an adaptation law.
//
// The law is any object with adapt_r() and adapt_q(), so another law is another class and nothing
// here changes. Time is passed in, there is no clock. No ROS.
#pragma once

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "rover_aekf_paper/ekf_core.hpp"

namespace rover_aekf_paper
{

class AdaptationLaw
{
public:
  virtual ~AdaptationLaw() = default;
  // The new R of info.source after a correction, `r` itself when nothing may change.
  virtual Eigen::MatrixXd adapt_r(
    const UpdateInfo & info, const Eigen::MatrixXd & r, const Eigen::MatrixXd & r0) = 0;
  // The new process noise of the step (12 values), `q_step` itself when nothing may change.
  virtual Vec adapt_q(
    const UpdateInfo & info, const Mat & f, const Mat & previous_posterior, const Vec & q_step,
    double dt, const Vec & q0_step) = 0;
};

// The state indices of a list of state names. Throws naming `where` for an unknown one.
std::vector<int> named_states(const std::vector<std::string> & names, const std::string & where);

struct SourceSpec
{
  std::vector<std::string> states;
  double default_variance;
};

// The Sources of the filter. The IMU is two sources, its orientation (roll, pitch, yaw) and its
// rates, because an IMU without orientation still gives the rates.
std::vector<Source> build_sources(
  const SourceSpec & wheels, const SourceSpec & body_yaw, const std::optional<SourceSpec> & imu,
  const std::optional<SourceSpec> & gps);

class Estimator
{
public:
  Estimator(
    std::vector<Source> sources, std::shared_ptr<AdaptationLaw> law,
    const std::vector<double> & q_rate,
    const std::vector<double> & p0, bool planar = true, double gate_probability = 1.0,
    double max_trace = 1e6);

  // Predict to `stamp` and correct with z of source `name`. False if the data was not used.
  // variance is the sensor's own variance of each value of z, used for the first measurement of the
  // source. A value that is not finite or not above zero is replaced by its default.
  bool process(
    const std::string & name, const Eigen::VectorXd & z, const Eigen::VectorXd & variance,
    double stamp);

  // (state, covariance) predicted to `stamp`, without changing the estimate.
  std::pair<Vec, Mat> state_at(double stamp) const;

  // What the adaptation has done, as text for /diagnostics.
  std::vector<std::pair<std::string, std::string>> report() const;

  const std::vector<Source> & sources() const {return sources_;}
  bool has_source(const std::string & name) const {return index_.count(name) > 0;}

private:
  std::vector<Source> sources_;
  std::map<std::string, size_t> index_;
  std::shared_ptr<AdaptationLaw> law_;
  Vec q_rate_, q0_rate_;
  EkfCore core_;
  std::optional<double> time_;  // s, of the state
  double last_dt_ = 0.0;
  std::map<std::string, Eigen::MatrixXd> r_, r0_;
  std::map<std::string, int> count_, gated_;
  int out_of_order_ = 0;
};

}  // namespace rover_aekf_paper
