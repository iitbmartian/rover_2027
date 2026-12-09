// The settings and the e-stop subscriptions of CommandGuard, for an arm actuator node.
#pragma once

#include <chrono>
#include <functional>
#include <optional>
#include <string>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "rover_actuators/shared/command_guard.hpp"
#include "rover_can/codec/board_params.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/header.hpp"

namespace rover_actuators
{

// Example: in the constructor of an actuator node, then in the command callback:
//   guard_ = std::make_unique<NodeGuard>(*this, [this]() {stop();}, [this]() {++refused_;});
//   if (!guard_->pass(command_is_zero, msg.header)) {return;}   // stopped or refused
class NodeGuard
{
public:
  // Declares obey_estop, estop_timeout, estop_topic, require_zero_after_stop, pause_as_zero
  // and max_command_age.
  // on_stop sends the stop: at once when the e-stop comes on, and for each command while it is on.
  // on_refuse counts a refused command.
  NodeGuard(rclcpp::Node & node, std::function<void()> on_stop, std::function<void()> on_refuse)
  : node_(node), on_stop_(std::move(on_stop)), on_refuse_(std::move(on_refuse))
  {
    GuardConfig config;
    config.obey_estop = node.declare_parameter<bool>("obey_estop", true);
    config.estop_timeout = rover_can::codec::seconds_param(node, "estop_timeout", 1.5, true);
    config.require_zero_after_stop = node.declare_parameter<bool>("require_zero_after_stop", true);
    config.pause_as_zero = rover_can::codec::seconds_param(node, "pause_as_zero", 0.5);
    config.max_command_age = rover_can::codec::seconds_param(node, "max_command_age", 0.5, true);
    const double now = rover_can::codec::steady_seconds();
    guard_ = CommandGuard(config, now);
    const auto topic = node.declare_parameter<std::string>("estop_topic", "safety/estop");
    if (!config.obey_estop) {
      return;
    }
    // As rover_node_kit's EstopFollower: a latched e-stop sent before the start, and live only publishers.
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
            guard_.need_zero();
            on_stop_();
          }
          silent_ = now_stopped;
        });
    }
  }

  // True: this command is to be sent. False: it was answered with a stop or refused (counted, and
  // warned about once a second). zero: it is a stop command.
  bool pass(bool zero, const std_msgs::msg::Header & header)
  {
    std::optional<double> age;  // a stamp of 0 is none
    if (header.stamp.sec != 0 || header.stamp.nanosec != 0) {
      age = (node_.now() - rclcpp::Time(header.stamp, node_.get_clock()->get_clock_type())).seconds();
    }
    switch (guard_.check(zero, age, rover_can::codec::steady_seconds())) {
      case Verdict::kSend:
        return true;
      case Verdict::kStop:
        on_stop_();
        return false;
      case Verdict::kStale:
        RCLCPP_WARN_THROTTLE(
          node_.get_logger(), *node_.get_clock(), 1000,
          "command refused: stamped %.2f s ago, more than max_command_age", *age);
        break;
      case Verdict::kWaitZero:
        RCLCPP_WARN_THROTTLE(
          node_.get_logger(), *node_.get_clock(), 1000,
          "command refused: it needs a zero command (or a pause) after the start, an e-stop or a "
          "lost board");
        break;
    }
    on_refuse_();
    return false;
  }

  // The next command has to be a zero (or follow a pause), as after an e-stop.
  void need_zero() {guard_.need_zero();}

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

  rclcpp::Node & node_;
  CommandGuard guard_;
  bool silent_ = false;  // the stop of a missing e-stop is sent
  rclcpp::TimerBase::SharedPtr watchdog_;
  std::function<void()> on_stop_, on_refuse_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr live_, latched_;
};

}  // namespace rover_actuators
