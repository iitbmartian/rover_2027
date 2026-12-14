#include "rover_can/parameters/parameter_reader.hpp"

#include <string>

namespace rover_can
{

ParameterReader::ParameterReader(rclcpp::Node & node)
: node_(node)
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

std::invalid_argument ParameterReader::not_set(
  const std::string & parameter, const std::string & file)
{
  return std::invalid_argument(
    "parameter " + parameter + " is not set; it belongs in configs/can/" + file);
}

}  // namespace rover_can
