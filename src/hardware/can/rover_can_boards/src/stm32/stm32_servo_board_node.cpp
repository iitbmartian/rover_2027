// The node of an STM32 board with a servo, program stm32_servo_board_node: plugin
// rover_can_boards::Stm32ServoBoardNode.
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_can_boards/board/board_node.hpp"
#include "rover_can_boards/stm32/stm32_servo_fields.hpp"

namespace rover_can_boards
{

// The board node for the boards that speak Stm32BoardState and Stm32ServoBoardCommand.
class Stm32ServoBoardNode : public BoardNode<Stm32ServoFields>
{
public:
  explicit Stm32ServoBoardNode(const rclcpp::NodeOptions & options)
  : BoardNode<Stm32ServoFields>(options) {}
};

}  // namespace rover_can_boards

RCLCPP_COMPONENTS_REGISTER_NODE(rover_can_boards::Stm32ServoBoardNode)
