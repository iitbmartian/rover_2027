// The one actuator node of the STM32 Blackpill boards that take a command topic and are sent one frame
// for it (wrist, base, gripper): tx topic, heartbeat, diagnostics, e-stop guard, refused count and
// the command callback. What differs between board classes is a Shape, chosen by the entry file of
// the class (src/stm32_blackpill/<class>_actuator_node.cpp). Ids, frame layouts and heartbeat have
// no default here: configs/ gives them (RequiredParams).
//
// A Shape is a class with:
//   using Command = <message of the command topic>;
//   static constexpr const char * kClass;   // class in configs/can/classes/
//   static constexpr const char * kTopic;   // default command topic
//   Shape(const RequiredParams &, BoardSender &, uint8_t node_id)   // declares its settings
//   bool zero(const Command &) const;                 // a stop command, always obeyed
//   std::optional<OutFrame> frame(const Command &);   // nullopt: refuse
//   std::optional<OutFrame> stop() const;             // the frame of an e-stop, nullopt: none
//   std::string describe(const Command &) const;      // the values, for the refusal warning
#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rover_actuators/shared/board_sender.hpp"
#include "rover_actuators/shared/node_guard.hpp"
#include "rover_actuators/shared/required_params.hpp"

namespace rover_actuators
{

// Example: the wrist node is this class with the shape of a motor pair, built in the entry file:
//   class WristActuatorNode : public BoardActuatorNode<MotorPairShape<WristMotors>> {...};
// With node_id unset, the constructor throws: parameter node_id is unset: it comes from
// configs/can/classes/wrist.yaml, ...
template<typename Shape>
class BoardActuatorNode : public rclcpp::Node
{
public:
  using Command = typename Shape::Command;

  BoardActuatorNode(const std::string & name, const rclcpp::NodeOptions & options)
  : rclcpp::Node(name, options), required_(*this, Shape::kClass), link_(*this, required_)
  {
    const auto node_id = static_cast<uint8_t>(required_.integer("node_id", 0, 63));
    shape_ = std::make_unique<Shape>(required_, link_, node_id);
    guard_ = std::make_unique<NodeGuard>(
      *this, [this]() {stop();}, [this]() {++link_.counts().refused;});
    commands_ = create_subscription<Command>(
      declare_parameter<std::string>("command_topic", Shape::kTopic),
      depth_param(*this, "command_depth", 10),
      [this](typename Command::ConstSharedPtr msg) {on_command(*msg);});
    link_.start(node_id);
  }

private:
  void stop()
  {
    if (const auto frame = shape_->stop()) {
      link_.send(*frame);
    }
  }

  void on_command(const Command & msg)
  {
    if (!guard_->pass(shape_->zero(msg), msg.header)) {
      return;
    }
    const auto frame = shape_->frame(msg);
    if (!frame) {
      ++link_.counts().refused;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000, "command refused, not finite or outside -1..1: %s",
        shape_->describe(msg).c_str());
      return;
    }
    link_.send(*frame);
  }

  const RequiredParams required_;
  BoardSender link_;
  std::unique_ptr<Shape> shape_;
  std::unique_ptr<NodeGuard> guard_;
  typename rclcpp::Subscription<Command>::SharedPtr commands_;
};

}  // namespace rover_actuators
