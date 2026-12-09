/// \file
/// Plugin rover_sensors::WristSensorNode, executable wrist_sensor_node: BoardSensorNode named
/// wrist_sensor, the name of its parameter file in rover_configs. It reads the wrist board.
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_sensors/stm32_blackpill/board_sensor_node.hpp"

namespace rover_sensors
{

class WristSensorNode : public BoardSensorNode
{
public:
  explicit WristSensorNode(const rclcpp::NodeOptions & options)
  : BoardSensorNode("wrist_sensor", options) {}
};

}  // namespace rover_sensors

RCLCPP_COMPONENTS_REGISTER_NODE(rover_sensors::WristSensorNode)
