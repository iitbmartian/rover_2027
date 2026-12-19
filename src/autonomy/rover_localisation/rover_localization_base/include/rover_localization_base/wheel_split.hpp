// Pick each wheel's drive and steer joint out of the joint states. No ROS.
#pragma once

#include <array>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "rover_localization_base/geometry.hpp"

namespace rover_localization_base
{

constexpr double kMinDt = 0.01;  // s between two outputs of one wheel, joint states arrive faster

struct WheelEncoder
{
  size_t wheel;  // index into kWheels
  double drive_position, steer_position;
  double drive_velocity, steer_velocity;
};

class EncoderSplitter
{
public:
  explicit EncoderSplitter(const std::array<Station, 4> & stations, double min_dt = kMinDt);

  // The wheels due now. Positive drive rolls the rover forward, positive steer points the wheel
  // left. stamp is the message time in seconds.
  std::vector<WheelEncoder> step(
    const std::vector<std::string> & names, const std::vector<double> & positions,
    const std::vector<double> & velocities, double stamp);

  // joints that were asked for and were not there
  const std::set<std::string> & missing() const {return missing_;}

private:
  struct Joint
  {
    double position, velocity;
  };
  bool joint(
    const std::string & name, const std::map<std::string, size_t> & index,
    const std::vector<double> & positions, const std::vector<double> & velocities, double stamp,
    Joint & out);

  std::array<Station, 4> stations_;
  double min_dt_;
  std::set<std::string> missing_;
  std::map<std::string, std::pair<double, double>> joint_last_;  // position, stamp
  std::array<double, 4> wheel_last_;
  std::array<bool, 4> has_last_ = {false, false, false, false};
};

}  // namespace rover_localization_base
