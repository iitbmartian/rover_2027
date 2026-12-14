// Declares the parameters of a node type-only and reads them. A parameter that is not set throws
// an error that names it and the file of configs/can that holds it.
#pragma once

#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

namespace rover_can
{

/// Declares and reads the parameters of one node, and keeps the names it declared for the table
/// of LiveParameters.
/**
 * A name read again after a reload is not declared twice: its current value is read.
 *
 * \code{.cpp}
 * rclcpp::Node node("example");
 * rover_can::ParameterReader reader(node);
 * const auto timeout = reader.optional<double>("timeout", "s without an answer");
 * EXPECT_FALSE(timeout.has_value());
 * EXPECT_THROW(reader.required<double>("period", "s", "supervisor.yaml"), std::invalid_argument);
 * EXPECT_EQ(reader.names().size(), 2u);
 * \endcode
 */
class ParameterReader
{
public:
  explicit ParameterReader(rclcpp::Node & node);

  /// The value of `parameter`; `file` is the file of configs/can that holds it, named when it is
  /// not set. \throws std::invalid_argument starting with the name when it cannot be read.
  template<typename T>
  T required(
    const std::string & parameter, const std::string & description, const std::string & file)
  {
    note(parameter);
    try {
      if (node_.has_parameter(parameter)) {
        return node_.get_parameter(parameter).get_value<T>();
      }
      return node_.declare_parameter<T>(parameter, descriptor(description));
    } catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException &) {
      throw not_set(parameter, file);
    } catch (const std::exception & error) {
      throw std::invalid_argument(parameter + ": " + error.what());
    }
  }

  /// The value of `parameter`, empty when it is not set.
  template<typename T>
  std::optional<T> optional(const std::string & parameter, const std::string & description)
  {
    note(parameter);
    try {
      if (!node_.has_parameter(parameter)) {
        node_.declare_parameter(
          parameter, rclcpp::ParameterValue(T{}).get_type(), descriptor(description));
      }
      T value{};
      if (node_.get_parameter(parameter, value)) {
        return value;
      }
      return std::nullopt;
    } catch (const std::exception & error) {
      throw std::invalid_argument(parameter + ": " + error.what());
    }
  }

  /// Every name asked for since the last forget().
  const std::vector<std::string> & names() const {return names_;}

  /// Starts the list of names again, before the values are read again.
  void forget() {names_.clear();}

private:
  static rcl_interfaces::msg::ParameterDescriptor descriptor(const std::string & description);
  static std::invalid_argument not_set(const std::string & parameter, const std::string & file);
  void note(const std::string & parameter) {names_.push_back(parameter);}

  rclcpp::Node & node_;
  std::vector<std::string> names_;
};

}  // namespace rover_can
