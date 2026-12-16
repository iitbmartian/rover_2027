#include "rover_can_bus/parameters/parameter_reader.hpp"

#include <string>
#include <utility>

namespace rover_can_bus
{

ParameterReader::ParameterReader(rclcpp::Node & node)
: parameters_(node.get_node_parameters_interface())
{
}

ParameterReader::ParameterReader(
  rclcpp::node_interfaces::NodeParametersInterface::SharedPtr parameters)
: parameters_(std::move(parameters))
{
}

rcl_interfaces::msg::ParameterDescriptor ParameterReader::descriptor(
  const std::string & description)
{
  rcl_interfaces::msg::ParameterDescriptor found;
  found.description = description;
  found.read_only = false;
  return found;
}

}  // namespace rover_can_bus
