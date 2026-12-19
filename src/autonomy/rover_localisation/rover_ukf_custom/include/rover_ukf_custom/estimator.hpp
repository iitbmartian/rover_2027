// The estimate of the rover: the UKF core fed in time order, each sensor with its own noise.
// Time is passed in, there is no clock. No ROS.
#pragma once

#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "rover_ukf_custom/ukf_core.hpp"

namespace rover_ukf_custom
{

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

struct CoreSettings
{
  bool planar = true;
  double gate_probability = 1.0;
  double max_trace = 1e6;
  double alpha = 1.0, beta = 2.0, kappa = 0.0;
};

class Estimator
{
public:
  Estimator(
    std::vector<Source> sources, const std::vector<double> & q_rate, const std::vector<double> & p0,
    const CoreSettings & core = CoreSettings());

  // Predict to `stamp` and correct with z of source `name`. False if the data was not used.
  // variance is the sensor's own variance of each value of z. A value that is not finite or not
  // above zero is replaced by the default of the source.
  bool process(
    const std::string & name, const Eigen::VectorXd & z, const Eigen::VectorXd & variance,
    double stamp);

  // (state, covariance) predicted to `stamp`, without changing the estimate.
  std::pair<Vec, Mat> state_at(double stamp) const;
  // Counters, as text for /diagnostics.
  std::vector<std::pair<std::string, std::string>> report() const;

  const std::vector<Source> & sources() const {return sources_;}
  bool has_source(const std::string & name) const {return index_.count(name) > 0;}

private:
  std::vector<Source> sources_;
  std::map<std::string, size_t> index_;
  Vec q_rate_;
  UkfCore core_;
  std::optional<double> time_;  // s, of the state
  std::map<std::string, int> count_, gated_;
  int out_of_order_ = 0;
};

}  // namespace rover_ukf_custom
