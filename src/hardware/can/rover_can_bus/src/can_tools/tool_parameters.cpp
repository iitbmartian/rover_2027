#include "rover_can_bus/can_tools/tool_parameters.hpp"

#include <string>
#include <vector>

namespace rover_can_bus
{

namespace
{

constexpr char kNames[] = "can/names.yaml";
constexpr char kSettings[] = "can/supervisor.yaml";
constexpr char kDriver[] = "can/driver.yaml";
constexpr char kIrqPriority[] = "irq_priority";

}  // namespace

ToolParameters::ToolParameters(const ConfigFiles & files)
: supervisor_(files.node_of(kSettings))
{
  const auto add = [this](const std::vector<rclcpp::Parameter> & more) {
      parameters_.insert(parameters_.end(), more.begin(), more.end());
    };
  add(files.parameters(kNames, supervisor_));
  add(files.parameters(kSettings, supervisor_));
  add(files.parameters("ros/" + supervisor_ + ".yaml", supervisor_));
  add(files.parameters(kDriver, files.node_of(kDriver), {kIrqPriority}));
}

}  // namespace rover_can_bus
