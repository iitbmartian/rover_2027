/// \file
/// Plugin rover_sensors::WheelSensorNode, executable wheel_sensor_node: BoardSensorNode named
/// wheel_sensor, the name of its parameter file in rover_configs. It reads the four wheel boards.
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_sensors/stm32_blackpill/board_sensor_node.hpp"

namespace rover_sensors
{

class WheelSensorNode : public BoardSensorNode
{
public:
  explicit WheelSensorNode(const rclcpp::NodeOptions & options)
  : BoardSensorNode("wheel_sensor", options) {}
};

}  // namespace rover_sensors

RCLCPP_COMPONENTS_REGISTER_NODE(rover_sensors::WheelSensorNode)
