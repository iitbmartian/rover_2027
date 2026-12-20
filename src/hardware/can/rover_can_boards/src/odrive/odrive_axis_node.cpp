// The node of an ODrive axis, program odrive_axis_node: plugin rover_can_boards::OdriveAxisNode.
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_can_boards/board/board_node.hpp"
#include "rover_can_boards/odrive/odrive_fields.hpp"

namespace rover_can_boards
{

// The board node for the boards that speak OdriveBoardState and OdriveBoardCommand.
class OdriveAxisNode : public BoardNode<OdriveFields>
{
public:
  explicit OdriveAxisNode(const rclcpp::NodeOptions & options)
  : BoardNode<OdriveFields>(options) {}
};

}  // namespace rover_can_boards

RCLCPP_COMPONENTS_REGISTER_NODE(rover_can_boards::OdriveAxisNode)
