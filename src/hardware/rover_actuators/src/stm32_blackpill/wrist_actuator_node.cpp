// The two wrist motors: wrist_commands (-1..1) to the board, and its heartbeat.
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_actuators/stm32_blackpill/board_actuator_node.hpp"
#include "rover_actuators/stm32_blackpill/motor_pair/motor_pair_shape.hpp"

namespace rover_actuators
{

class WristActuatorNode : public BoardActuatorNode<MotorPairShape<WristMotors>>
{
public:
  explicit WristActuatorNode(const rclcpp::NodeOptions & options)
  : BoardActuatorNode<MotorPairShape<WristMotors>>("wrist_actuator", options) {}
};

}  // namespace rover_actuators

RCLCPP_COMPONENTS_REGISTER_NODE(rover_actuators::WristActuatorNode)
