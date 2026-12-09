// The four wheel boards: hw/drive/duty (-1..1 for eight joints) to one motors frame for each board,
// and the heartbeat. Nothing is read from the bus: rover_sensors reads the boards and can_manager of
// rover_can judges their heartbeat replies.
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_actuators/stm32_blackpill/board_actuator_node.hpp"
#include "rover_actuators/stm32_blackpill/wheel/wheel_shape.hpp"

namespace rover_actuators
{

class WheelActuatorNode : public BoardActuatorNode<WheelShape>
{
public:
  explicit WheelActuatorNode(const rclcpp::NodeOptions & options)
  : BoardActuatorNode<WheelShape>("wheel_actuator", options) {}
};

}  // namespace rover_actuators

RCLCPP_COMPONENTS_REGISTER_NODE(rover_actuators::WheelActuatorNode)
