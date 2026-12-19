// The node of an STM32 board, program stm32_board_node: plugin rover_can_boards::Stm32BoardNode.
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_can_boards/board/board_node.hpp"
#include "rover_can_boards/stm32/stm32_fields.hpp"

namespace rover_can_boards
{

// The board node for the boards that speak Stm32BoardState and Stm32BoardCommand.
class Stm32BoardNode : public BoardNode<Stm32Fields>
{
public:
  explicit Stm32BoardNode(const rclcpp::NodeOptions & options)
  : BoardNode<Stm32Fields>(options) {}
};

}  // namespace rover_can_boards

RCLCPP_COMPONENTS_REGISTER_NODE(rover_can_boards::Stm32BoardNode)
