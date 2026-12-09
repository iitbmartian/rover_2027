// The gripper, the sending side: gripper_commands (-1..1, motor and servo) to the board, the start
// message it needs before it streams, and a heartbeat. When the commands stop, the motor is stopped and
// the servo held where it was.
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_actuators/stm32_blackpill/board_actuator_node.hpp"
#include "rover_actuators/stm32_blackpill/gripper/gripper_shape.hpp"

namespace rover_actuators
{

class GripperActuatorNode : public BoardActuatorNode<GripperShape>
{
public:
  explicit GripperActuatorNode(const rclcpp::NodeOptions & options)
  : BoardActuatorNode<GripperShape>("gripper_actuator", options) {}
};

}  // namespace rover_actuators

RCLCPP_COMPONENTS_REGISTER_NODE(rover_actuators::GripperActuatorNode)
