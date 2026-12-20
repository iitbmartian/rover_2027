// Declares the parameters of a node type-only and reads them. A parameter that is not set throws
// an error that names it and the file of configs/can that holds it.
#pragma once

#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/node_interfaces/node_parameters_interface.hpp"
#include "rclcpp/rclcpp.hpp"

namespace rover_can_bus
{

/// A parameter that has no value: its message names it and the file of configs/ that holds it, in
/// configs/can unless `file` has a folder, such as bench/boards.yaml.
class ParameterNotSet : public std::invalid_argument
{
public:
  ParameterNotSet(const std::string & parameter, const std::string & file)
  : std::invalid_argument(
      "parameter " + parameter + " is not set; it belongs in configs/" +
      (file.find('/') == std::string::npos ? "can/" : "") + file) {}
};

/// Declares and reads the parameters of one node, and keeps the names it declared for the table
/// of LiveParameters.
/**
 * A name read again after a reload is not declared twice: its current value is read.
 *
 * \code{.cpp}
 * rclcpp::Node node("example");
 * rover_can_bus::ParameterReader reader(node);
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

  /// For a node that is not an rclcpp::Node, such as a lifecycle node: its parameters interface.
  explicit ParameterReader(rclcpp::node_interfaces::NodeParametersInterface::SharedPtr parameters);

  /// The value of `parameter`; `file` is the file of configs/can that holds it, named when it is
  /// not set. \throws ParameterNotSet when it is not set, std::invalid_argument starting with the
  /// name when it cannot be read.
  template<typename T>
  T required(
    const std::string & parameter, const std::string & description, const std::string & file)
  {
    note(parameter);
    try {
      if (parameters_->has_parameter(parameter)) {
        return parameters_->get_parameter(parameter).get_value<T>();
      }
      const rclcpp::ParameterValue declared = parameters_->declare_parameter(
        parameter, rclcpp::ParameterValue(T{}).get_type(), descriptor(description), false);
      if (declared.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
        throw ParameterNotSet(parameter, file);
      }
      return declared.get<T>();
    } catch (const ParameterNotSet &) {
      throw;
    } catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException &) {
      throw ParameterNotSet(parameter, file);
    } catch (const rclcpp::exceptions::ParameterUninitializedException &) {
      throw ParameterNotSet(parameter, file);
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
      if (!parameters_->has_parameter(parameter)) {
        parameters_->declare_parameter(
          parameter, rclcpp::ParameterValue(T{}).get_type(), descriptor(description), false);
      }
      rclcpp::Parameter found;
      if (parameters_->get_parameter(parameter, found)) {
        return found.get_value<T>();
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
  void note(const std::string & parameter) {names_.push_back(parameter);}

  rclcpp::node_interfaces::NodeParametersInterface::SharedPtr parameters_;
  std::vector<std::string> names_;
};

}  // namespace rover_can_bus
