// Checks of one new parameter value, for the entries of LiveParameters. Each returns the reason a
// value is refused, empty when it is accepted.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "rclcpp/node_interfaces/node_parameters_interface.hpp"
#include "rover_can_bus/parameters/parameter_entry.hpp"

namespace rover_can_bus
{

// Example:
//   const ParameterCheck check = ParameterChecks::whole_number("rx_depth", 1, 1000000);
//   const std::string why = check(rclcpp::ParameterValue(int64_t{0}));  // "rx_depth: 0 is not ..."
class ParameterChecks
{
public:
  // A number above zero, at most high (1e6 unless given), not NaN.
  static ParameterCheck above_zero(const std::string & name, double high = 1e6);
  // A whole number from low to high.
  static ParameterCheck whole_number(const std::string & name, int64_t low, int64_t high);
  // A number from low to high, not NaN.
  static ParameterCheck number_between(const std::string & name, double low, double high);
  static ParameterCheck flag(const std::string & name);
  // Text that is not empty.
  static ParameterCheck text(const std::string & name);
  // The name of a network interface: 1 to 15 characters.
  static ParameterCheck interface_name(const std::string & name);
  // A topic pattern that holds {device} once.
  static ParameterCheck device_pattern(const std::string & name);
  // A list of cpu numbers, none below zero.
  static ParameterCheck cpu_list(const std::string & name);
  // A relative or absolute topic or service name: letters, digits, _, / and ~, no empty part.
  static ParameterCheck topic_name(const std::string & name);
  // One of the given words.
  static ParameterCheck one_of(const std::string & name, std::vector<std::string> words);
  // A list of text whose entries are among the given names; an empty entry is allowed.
  static ParameterCheck names_in(const std::string & name, std::vector<std::string> known);
  // Any value of the declared type.
  static ParameterCheck any();

  // Checks the values that are set now, at the start of a node: LiveParameters checks only a
  // change. Throws std::invalid_argument with the reason of the first one refused.
  static void check_set(
    const rclcpp::node_interfaces::NodeParametersInterface & parameters,
    const std::vector<ParameterEntry> & entries);
};

}  // namespace rover_can_bus
