// Virtual constraint torques that hold the rocker suspension. No ROS.
//
// Each constraint (a, b, ratio) asks for pos[a] - ratio * pos[b] to stay at its rest value, which
// is captured once the rover has settled. A CAD nominal reference would push against the residual
// that settling leaves behind and shove the rover along.
#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

namespace rover_gazebo
{

constexpr std::size_t kJoints = 4;

struct Constraint
{
  std::size_t a;  // index into the joint list
  std::size_t b;
  double ratio;
};

struct Gains
{
  double stiffness;        // N m per rad of residual
  double damping;          // N m per rad/s of residual rate
  double max_torque;       // N m, per joint
  double max_torque_rate;  // N m/s
  double velocity_filter_tau;  // s, 0 disables the filter
};

struct GainField
{
  const char * name;  // parameter name
  double Gains::* member;
};

// one list, so reading and checking cannot disagree about the names
constexpr std::array<GainField, 5> kGainFields{{
  {"stiffness", &Gains::stiffness},
  {"damping", &Gains::damping},
  {"max_torque", &Gains::max_torque},
  {"max_torque_rate", &Gains::max_torque_rate},
  {"velocity_filter_tau", &Gains::velocity_filter_tau},
}};

// Why a gain, limit or delay cannot be used, naming it. Empty if it can.
std::string value_problem(const std::string & name, double value);

using Values = std::array<double, kJoints>;

class RockerCoupler
{
public:
  explicit RockerCoupler(std::vector<Constraint> constraints);

  bool has_rest() const {return rest_.has_value();}
  void capture(const Values & pos);
  void set_rest_to_zero();

  // One control step. Returns the torques in the order of the joint list. The rest pose must be
  // set.
  Values step(const Values & pos, const Values & vel, double dt, const Gains & gains);

  // The torques of the last step, so a bad reading can leave them alone.
  const Values & last_torque() const {return prev_torque_;}

private:
  Values velocities(const Values & vel, double tau, double dt);

  std::vector<Constraint> constraints_;
  std::optional<std::vector<double>> rest_;
  Values prev_torque_{};
  Values filtered_{};
  bool filter_started_ = false;
};

}  // namespace rover_gazebo
