#include "rover_localization_base/parameter_guard.hpp"

#include <cmath>
#include <stdexcept>

namespace rover_localization_base
{

std::string number_problem(
  const std::string & name, double value, const std::set<std::string> & signed_names,
  const std::set<std::string> & positive)
{
  if (!std::isfinite(value)) {
    return "parameter " + name + " must be a finite number, got " + std::to_string(value);
  }
  if (positive.count(name) && !(value > 0.0)) {
    return "parameter " + name + " must be greater than zero, got " + std::to_string(value);
  }
  if (!signed_names.count(name) && value < 0.0) {
    return "parameter " + name + " must not be negative, got " + std::to_string(value);
  }
  return "";
}

namespace
{

// Numbers only: texts, booleans and arrays are the node's own business.
bool number_of(const rclcpp::Parameter & parameter, double & value)
{
  switch (parameter.get_type()) {
    case rclcpp::ParameterType::PARAMETER_DOUBLE:
      value = parameter.as_double();
      return true;
    case rclcpp::ParameterType::PARAMETER_INTEGER:
      value = static_cast<double>(parameter.as_int());
      return true;
    default:
      return false;
  }
}

}  // namespace

ParameterGuard::ParameterGuard(
  rclcpp::Node & node, const std::vector<std::string> & names,
  const std::set<std::string> & signed_names, const std::set<std::string> & positive,
  const std::set<std::string> & fixed)
{
  for (const auto & name : names) {
    double value = 0.0;
    if (number_of(node.get_parameter(name), value)) {
      const auto why = number_problem(name, value, signed_names, positive);
      if (!why.empty()) {
        throw std::invalid_argument(why);
      }
    }
  }
  const std::set<std::string> checked(names.begin(), names.end());
  handle_ = node.add_on_set_parameters_callback(
    [ = ](const std::vector<rclcpp::Parameter> & parameters) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      for (const auto & p : parameters) {
        std::string why;
        double value = 0.0;
        if (fixed.count(p.get_name())) {
          why = "parameter " + p.get_name() + " is only read at start";
        } else if (checked.count(p.get_name()) && number_of(p, value)) {
          why = number_problem(p.get_name(), value, signed_names, positive);
        }
        if (!why.empty()) {
          result.successful = false;
          result.reason = why;
          return result;
        }
      }
      return result;
    });
}

}  // namespace rover_localization_base
