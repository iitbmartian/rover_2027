// The link base: base_commands (-1..1, two motors) to the board, and its heartbeat.
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_actuators/stm32_blackpill/board_actuator_node.hpp"
#include "rover_actuators/stm32_blackpill/motor_pair/motor_pair_shape.hpp"

namespace rover_actuators
{

class BaseActuatorNode : public BoardActuatorNode<MotorPairShape<BaseMotors>>
{
public:
  explicit BaseActuatorNode(const rclcpp::NodeOptions & options)
  : BoardActuatorNode<MotorPairShape<BaseMotors>>("base_actuator", options) {}
};

}  // namespace rover_actuators

RCLCPP_COMPONENTS_REGISTER_NODE(rover_actuators::BaseActuatorNode)
