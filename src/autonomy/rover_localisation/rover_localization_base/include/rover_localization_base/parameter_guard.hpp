// Refuse parameter values that would make a node misbehave, at start and while it runs.
#pragma once

#include <set>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

namespace rover_localization_base
{

// What is wrong with a number, or an empty text. `signed_names` may be negative, `positive` names
// must be above zero, any other number must not be negative.
std::string number_problem(
  const std::string & name, double value, const std::set<std::string> & signed_names,
  const std::set<std::string> & positive);

// Checks the declared parameters `names` now (throws std::invalid_argument naming the first wrong
// one) and every later change. `fixed` names are only read at start, changing them is refused.
class ParameterGuard
{
public:
  ParameterGuard(
    rclcpp::Node & node, const std::vector<std::string> & names,
    const std::set<std::string> & signed_names, const std::set<std::string> & positive,
    const std::set<std::string> & fixed);

private:
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr handle_;
};

}  // namespace rover_localization_base
