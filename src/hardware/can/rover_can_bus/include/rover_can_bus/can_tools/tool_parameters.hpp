// ToolParameters: the parameters a command line tool gives its node, as a launch gives them.
#pragma once

#include <string>
#include <vector>

#include "rclcpp/parameter.hpp"
#include "rover_can_bus/can_tools/config_files.hpp"

namespace rover_can_bus
{

/// The supervisor's parameters from the installed files: names.yaml, supervisor.yaml, the
/// buses, boards and layouts that rover_configs writes for the supervisor, and the driver's
/// irq_priority.
/**
 * \code{.cpp}
 * const rover_can_bus::ToolParameters tool(rover_can_bus::ConfigFiles::installed());
 * rclcpp::NodeOptions options;
 * options.parameter_overrides(tool.parameters());
 * EXPECT_FALSE(tool.supervisor().empty());
 * \endcode
 */
class ToolParameters
{
public:
  /// \throws std::runtime_error naming the file that cannot be read.
  explicit ToolParameters(const ConfigFiles & files);

  /// The node name of the supervisor, the block of supervisor.yaml.
  const std::string & supervisor() const {return supervisor_;}

  /// Parameter overrides for a node that reads SupervisorParameters.
  const std::vector<rclcpp::Parameter> & parameters() const {return parameters_;}

private:
  std::string supervisor_;
  std::vector<rclcpp::Parameter> parameters_;
};

}  // namespace rover_can_bus
