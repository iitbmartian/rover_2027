/// \file
/// Plugin rover_sensors::GripperSensorNode, executable gripper_sensor_node: BoardSensorNode named
/// gripper_sensor, the name of its parameter file in rover_configs. It reads the gripper board.
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_sensors/stm32_blackpill/board_sensor_node.hpp"

namespace rover_sensors
{

class GripperSensorNode : public BoardSensorNode
{
public:
  explicit GripperSensorNode(const rclcpp::NodeOptions & options)
  : BoardSensorNode("gripper_sensor", options) {}
};

}  // namespace rover_sensors

RCLCPP_COMPONENTS_REGISTER_NODE(rover_sensors::GripperSensorNode)
