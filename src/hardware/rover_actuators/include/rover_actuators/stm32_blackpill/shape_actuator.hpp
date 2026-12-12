// The sending side of one STM32 Blackpill board: its command topic, one frame or more for each
// command, the tx topic and heartbeat of the board, diagnostics, the brake guard and the refused
// count. What differs between board classes is a Shape: the wheels, the wrist and link base (a
// motor pair) and the gripper. BoardActuatorNode (src/board_actuator_node.cpp) picks the shape by
// parameter class. Ids, frame layouts, heartbeat, depths and the guard's settings have no default
// here: configs/ and the settings files give them (RequiredParams). The topic names default to
// those of rover_can's can_topics.yaml, which a test proves equal; "{device}" in a topic is the
// board's name.
//
// A Shape is a class with:
//   using Command = <message of the command topic>;
//   static constexpr const char * kClass;           // class in configs/can/classes/
//   static constexpr const char * kTopic;           // default command topic
//   static constexpr const char * kTopicParameter;  // the parameter that names it
//   static std::vector<Board> boards(const RequiredParams &);   // its board: name, node id
//   Shape(const RequiredParams &, BoardSender &)    // declares its settings
//   void received(const Command &);                 // every command, first, even a stopped one
//   bool zero(const Command &) const;               // a stop command, always obeyed
//   std::optional<Frames> frames(const Command &);  // the frames to send; nullopt: refuse
//   Frames stop();                                  // the frames of a brake, empty: none
//   std::string describe(const Command &) const;    // why it was refused, for the warning
#pragma once

#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rover_actuators/shared/board_actuator.hpp"
#include "rover_actuators/shared/board_sender.hpp"
#include "rover_actuators/shared/node_guard.hpp"
#include "rover_actuators/shared/required_params.hpp"

namespace rover_actuators
{

// Example: the node fr_actuator, parameter class wheel, makes
//   ShapeActuator<WheelShape> actuator(required);   // hw/drive/fr/duty in, can/fr/tx out
// and wrist_actuator makes ShapeActuator<MotorPairShape<WristMotors>>. With node_id unset the
// constructor throws: parameter node_id is unset: it comes from configs/can/classes/wheel.yaml, ...
// Safety: an engaged brake (obey_brake) answers every command with the shape's stop frames, and the
// guard's other rules (zero first, stale command) refuse a command and count it. A node whose
// obey_brake is false hears no brake: the wheel nodes are set so, as drive_actuator passes the
// braking effort of a brake.
template<typename Shape>
class ShapeActuator : public BoardActuator
{
public:
  using Command = typename Shape::Command;

  explicit ShapeActuator(const RequiredParams & required)
  : node_(required.node()), link_(node_, required, Shape::boards(required))
  {
    shape_ = std::make_unique<Shape>(required, link_);
    guard_ = std::make_unique<NodeGuard>(required, [this]() {stop();}, [this]() {link_.refuse();});
    const auto topic = codec::device_topic(
      node_.declare_parameter<std::string>(Shape::kTopicParameter, Shape::kTopic), link_.name());
    commands_ = node_.create_subscription<Command>(
      topic, required.depth("command_depth"),
      [this](typename Command::ConstSharedPtr msg) {on_command(*msg);});
    link_.start();
  }

private:
  void send(const Frames & frames)
  {
    for (const auto & [board, frame] : frames) {
      link_.send(board, frame);
    }
  }

  void stop() {send(shape_->stop());}

  void on_command(const Command & msg)
  {
    shape_->received(msg);
    if (!guard_->pass(shape_->zero(msg), msg.header)) {
      return;
    }
    const auto frames = shape_->frames(msg);
    if (!frames) {
      link_.refuse();
      RCLCPP_WARN_THROTTLE(
        node_.get_logger(), *node_.get_clock(), 1000, "command refused, %s",
        shape_->describe(msg).c_str());
      return;
    }
    send(*frames);
  }

  rclcpp::Node & node_;
  BoardSender link_;
  std::unique_ptr<Shape> shape_;
  std::unique_ptr<NodeGuard> guard_;
  typename rclcpp::Subscription<Command>::SharedPtr commands_;
};

}  // namespace rover_actuators
