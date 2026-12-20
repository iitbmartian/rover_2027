// Hears a topic that tells a state, such as the brake, whichever way its publisher sends it.
#pragma once

#include <functional>
#include <string>

#include "rclcpp/rclcpp.hpp"

namespace rover_can_bus
{

// A live and a latched subscription of one topic. A latched one alone never hears a publisher that
// is not latched, and a live one alone misses what was sent before the node started. A message of a
// latched publisher arrives on both, so `heard` must take the same state twice.
//
// Example (inside a node's constructor):
//   brake_ = std::make_unique<StateSubscription<std_msgs::msg::Bool>>(
//     *this, "safety/brake", [this](const std_msgs::msg::Bool & brake) {on_brake(brake.data);});
template<typename Message>
class StateSubscription
{
public:
  using Heard = std::function<void(const Message &)>;

  StateSubscription(rclcpp::Node & node, const std::string & topic, Heard heard)
  {
    const auto take = [heard](typename Message::ConstSharedPtr message) {heard(*message);};
    live_ = node.create_subscription<Message>(
      topic, rclcpp::QoS(rclcpp::KeepLast(10)).reliable(), take);
    // a publisher that is not latched does not match the latched one, which is expected: no warning
    rclcpp::SubscriptionOptions quiet;
    quiet.event_callbacks.incompatible_qos_callback =
      [](rclcpp::QOSRequestedIncompatibleQoSInfo &) {};
    latched_ = node.create_subscription<Message>(
      topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(), take, quiet);
  }

private:
  typename rclcpp::Subscription<Message>::SharedPtr live_;
  typename rclcpp::Subscription<Message>::SharedPtr latched_;
};

}  // namespace rover_can_bus
