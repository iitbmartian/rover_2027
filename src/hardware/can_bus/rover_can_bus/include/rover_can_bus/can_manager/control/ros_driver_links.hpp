// The driver's lifecycle and set_boards services, called without waiting. Needs rclcpp.
#pragma once

#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "lifecycle_msgs/srv/change_state.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_can_bus/can_manager/control/driver_links.hpp"
#include "rover_msgs/srv/can_boards.hpp"

namespace rover_can_bus
{

// DriverLinks over ROS service clients. A service that is not there answers at once with a failure.
//
// Example (inside the node's constructor):
//   RosDriverLinks links(*this, settings.get_state_service, settings.change_state_service,
//     settings.set_boards_service);
//   Controller controller(options, names, links, note);
class RosDriverLinks : public DriverLinks
{
public:
  RosDriverLinks(
    rclcpp::Node & node, const std::string & get_state, const std::string & change_state,
    const std::string & set_boards);

  // when the driver last said it changed something: what it reported before that is old
  const rclcpp::Time & changed() const {return changed_;}

  void get_state(std::function<void(std::optional<StackState>)> done) override;
  void change_state(Transition transition, std::function<void(bool)> done) override;
  void set_boards(
    const std::vector<std::string> & boards, bool enable,
    std::function<void(bool, const std::string &)> done) override;
  void give_up() override;

private:
  rclcpp::Node & node_;
  rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedPtr state_;
  rclcpp::Client<lifecycle_msgs::srv::ChangeState>::SharedPtr change_;
  rclcpp::Client<rover_msgs::srv::CanBoards>::SharedPtr boards_;
  rclcpp::Time changed_{0, 0, RCL_ROS_TIME};
};

}  // namespace rover_can_bus
