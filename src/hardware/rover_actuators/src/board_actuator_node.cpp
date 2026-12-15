// The actuator node of one ODrive board of configs/can/boards.yaml: shoulder_actuator and
// elbow_actuator are this one executable, named by the launch. Parameter class
// picks what the board is sent; parameter device names the board in its topics.
#include <memory>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_actuators/odrive/odrive_actuator.hpp"
#include "rover_actuators/shared/board_actuator.hpp"
#include "rover_actuators/shared/required_params.hpp"

namespace rover_actuators
{

// Example: ros2 run rover_actuators board_actuator_node --ros-args -r __node:=shoulder_actuator
//   --params-file shoulder_actuator.yaml   (class odrive, device shoulder, node_id, layouts)
// A class this node does not serve stops it, naming the class and the ones it serves.
class BoardActuatorNode : public rclcpp::Node
{
public:
  explicit BoardActuatorNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("board_actuator", options),
    class_(RequiredParams(*this, "").value<std::string>("class")),
    required_(*this, class_)
  {
    actuator_ = make();
  }

private:
  std::unique_ptr<BoardActuator> make() const
  {
    if (class_ == "odrive") {
      return std::make_unique<OdriveActuator>(required_);
    }
    throw std::invalid_argument(
            "parameter class is " + class_ +
            ", which this node does not serve: the only class is odrive");
  }

  const std::string class_;
  const RequiredParams required_;
  std::unique_ptr<BoardActuator> actuator_;
};

}  // namespace rover_actuators

RCLCPP_COMPONENTS_REGISTER_NODE(rover_actuators::BoardActuatorNode)
