// The settings and the e-stop subscriptions of CommandGuard, for an arm actuator node.
#pragma once

#include <chrono>
#include <functional>
#include <string>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "rover_actuators/command_guard.hpp"
#include "rover_can/codec/board_params.hpp"
#include "std_msgs/msg/bool.hpp"

namespace rover_actuators
{

class NodeGuard
{
public:
  // Declares obey_estop, estop_timeout and estop_topic. on_stop sends the stop at once, when the e-stop comes on.
  NodeGuard(rclcpp::Node & node, std::function<void()> on_stop)
  : on_stop_(std::move(on_stop))
  {
    GuardConfig config;
    config.obey_estop = node.declare_parameter<bool>("obey_estop", true);
    config.estop_timeout = rover_can::codec::seconds_param(node, "estop_timeout", 0.0, true);
    const double now = rover_can::codec::steady_seconds();
    guard_ = CommandGuard(config, now);
    const auto topic = node.declare_parameter<std::string>("estop_topic", "mobility/estop");
    if (!config.obey_estop) {
      return;
    }
    // As rover_ros_utils.estop: a latched e-stop sent before the start, and live only publishers.
    // The latched subscription cannot match a live publisher, which is not worth a warning.
    auto callback = [this](std_msgs::msg::Bool::ConstSharedPtr msg) {on_estop(msg->data);};
    live_ = node.create_subscription<std_msgs::msg::Bool>(
      topic, rclcpp::QoS(rclcpp::KeepLast(10)).reliable(), callback);
    rclcpp::SubscriptionOptions quiet;
    quiet.use_default_callbacks = false;
    latched_ = node.create_subscription<std_msgs::msg::Bool>(
      topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(), callback, quiet);
    if (config.estop_timeout > 0.0) {
      // no commands may be flowing: the stop is also sent when the silence begins
      watchdog_ = node.create_wall_timer(
        std::chrono::duration<double>(config.estop_timeout / 4.0), [this]() {
          const bool now_stopped = guard_.stopped(rover_can::codec::steady_seconds());
          if (now_stopped && !silent_) {
            on_stop_();
          }
          silent_ = now_stopped;
        });
    }
  }

  CommandGuard & guard() {return guard_;}

private:
  void on_estop(bool engaged)
  {
    const double now = rover_can::codec::steady_seconds();
    const bool was = guard_.stopped(now);
    guard_.estop(engaged, now);
    if (engaged && !was) {
      on_stop_();
    }
  }

  CommandGuard guard_;
  bool silent_ = false;  // the stop of a missing e-stop is sent
  rclcpp::TimerBase::SharedPtr watchdog_;
  std::function<void()> on_stop_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr live_, latched_;
};

}  // namespace rover_actuators
