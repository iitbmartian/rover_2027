/// \file
/// Plugin rover_sensors::BaseSensorNode, executable base_sensor_node: BoardSensorNode named
/// base_sensor, the name of its parameter file in rover_configs. It reads the link base board.
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_sensors/stm32_blackpill/board_sensor_node.hpp"

namespace rover_sensors
{

class BaseSensorNode : public BoardSensorNode
{
public:
  explicit BaseSensorNode(const rclcpp::NodeOptions & options)
  : BoardSensorNode("base_sensor", options) {}
};

}  // namespace rover_sensors

RCLCPP_COMPONENTS_REGISTER_NODE(rover_sensors::BaseSensorNode)
