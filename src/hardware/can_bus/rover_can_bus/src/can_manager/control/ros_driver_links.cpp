#include "rover_can_bus/can_manager/control/ros_driver_links.hpp"

#include <memory>

#include "lifecycle_msgs/msg/state.hpp"
#include "lifecycle_msgs/msg/transition.hpp"

namespace rover_can_bus
{

using lifecycle_msgs::srv::ChangeState;
using lifecycle_msgs::srv::GetState;
using rover_msgs::srv::CanBoards;

RosDriverLinks::RosDriverLinks(
  rclcpp::Node & node, const std::string & get_state, const std::string & change_state,
  const std::string & set_boards)
: node_(node),
  state_(node.create_client<GetState>(get_state)),
  change_(node.create_client<ChangeState>(change_state)),
  boards_(node.create_client<CanBoards>(set_boards)) {}

void RosDriverLinks::get_state(std::function<void(std::optional<StackState>)> done)
{
  if (!state_->service_is_ready()) {
    done(std::nullopt);
    return;
  }
  state_->async_send_request(
    std::make_shared<GetState::Request>(),
    [done](rclcpp::Client<GetState>::SharedFuture future) {
      using State = lifecycle_msgs::msg::State;
      switch (future.get()->current_state.id) {
        case State::PRIMARY_STATE_UNCONFIGURED: done(StackState::kUnconfigured); break;
        case State::PRIMARY_STATE_INACTIVE: done(StackState::kInactive); break;
        case State::PRIMARY_STATE_ACTIVE: done(StackState::kActive); break;
        default: done(StackState::kOther);
      }
    });
}

void RosDriverLinks::change_state(
  rover_can_bus::Transition transition,
  std::function<void(bool)> done)
{
  if (!change_->service_is_ready()) {
    done(false);
    return;
  }
  using Id = lifecycle_msgs::msg::Transition;
  auto request = std::make_shared<ChangeState::Request>();
  request->transition.id =
    transition == rover_can_bus::Transition::kConfigure ? Id::TRANSITION_CONFIGURE :
    transition == rover_can_bus::Transition::kActivate ? Id::TRANSITION_ACTIVATE :
    Id::TRANSITION_DEACTIVATE;
  change_->async_send_request(
    request, [this, done](rclcpp::Client<ChangeState>::SharedFuture future) {
      changed_ = node_.now();
      done(future.get()->success);
    });
}

void RosDriverLinks::set_boards(
  const std::vector<std::string> & boards, bool enable,
  std::function<void(bool, const std::string &)> done)
{
  if (!boards_->service_is_ready()) {
    done(false, std::string(boards_->get_service_name()) + " is not available");
    return;
  }
  auto request = std::make_shared<CanBoards::Request>();
  request->boards = boards;
  request->enable = enable;
  boards_->async_send_request(
    request, [this, done](rclcpp::Client<CanBoards>::SharedFuture future) {
      changed_ = node_.now();
      done(future.get()->success, future.get()->message);
    });
}

void RosDriverLinks::give_up()
{
  state_->prune_pending_requests();
  change_->prune_pending_requests();
  boards_->prune_pending_requests();
}

}  // namespace rover_can_bus
