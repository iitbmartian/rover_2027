// The one actuator node of the STM32 Blackpill boards: a command topic, one frame or more for each
// command, the tx topic and heartbeat of each board it serves, diagnostics, the e-stop guard and the
// refused count. What differs between board classes is a Shape, chosen by the entry file of the
// class (src/stm32_blackpill/<class>_actuator_node.cpp): the wrist, base and gripper have one board
// each, the wheels four boards that one command serves. Ids, frame layouts, heartbeat, depths and
// the guard's settings have no default here: configs/ and the settings files give them
// (RequiredParams). The topic names default to those of rover_can's can_topics.yaml, which a test
// proves equal.
//
// A Shape is a class with:
//   using Command = <message of the command topic>;
//   static constexpr const char * kClass;           // class in configs/can/classes/
//   static constexpr const char * kTopic;           // default command topic
//   static constexpr const char * kTopicParameter;  // the parameter that names it
//   static std::vector<Board> boards(const RequiredParams &);   // its boards: name, node id
//   Shape(const RequiredParams &, BoardSender &)    // declares its settings
//   void received(const Command &);                 // every command, first, even a stopped one
//   bool zero(const Command &) const;               // a stop command, always obeyed
//   std::optional<Frames> frames(const Command &);  // a frame for each board sent one; nullopt: refuse
//   Frames stop();                                  // the frames of an e-stop, empty: none
//   std::string describe(const Command &) const;    // why it was refused, for the warning
#pragma once

#include <memory>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rover_actuators/shared/board_sender.hpp"
#include "rover_actuators/shared/node_guard.hpp"
#include "rover_actuators/shared/required_params.hpp"

namespace rover_actuators
{

// Example: the wrist node is this class with the shape of a motor pair, built in the entry file:
//   class WristActuatorNode : public BoardActuatorNode<MotorPairShape<WristMotors>> {...};
// and the wheel node is this class with WheelShape, four boards in one node.
// With node_id unset, the constructor throws: parameter node_id is unset: it comes from
// configs/can/classes/wrist.yaml, ... With a parameter class that names another class than the
// shape's (the file of another board node), it throws too, naming both.
// Safety: an engaged or silent e-stop (obey_estop, estop_timeout) answers every command with the
// shape's stop frames, and the guard's other rules (zero first, stale command) refuse a command and
// count it for every board. A node whose obey_estop is false hears no e-stop: the wheel node is set
// so, as drive_actuator passes the braking effort of an e-stop and has its own estop_timeout.
template<typename Shape>
class BoardActuatorNode : public rclcpp::Node
{
public:
  using Command = typename Shape::Command;

  BoardActuatorNode(const std::string & name, const rclcpp::NodeOptions & options)
  : rclcpp::Node(name, options), required_(*this, Shape::kClass),
    link_(*this, required_, Shape::boards(of_class(required_)))
  {
    shape_ = std::make_unique<Shape>(required_, link_);
    guard_ = std::make_unique<NodeGuard>(required_, [this]() {stop();}, [this]() {link_.refuse();});
    commands_ = create_subscription<Command>(
      declare_parameter<std::string>(Shape::kTopicParameter, Shape::kTopic),
      required_.depth("command_depth"),
      [this](typename Command::ConstSharedPtr msg) {on_command(*msg);});
    link_.start();
  }

private:
  // The settings, after the check that they are those of this class: parameter class, which
  // rover_configs writes into the file of each node.
  static const RequiredParams & of_class(const RequiredParams & required)
  {
    const auto given = required.value<std::string>("class");
    if (given != Shape::kClass) {
      throw std::invalid_argument(
              "parameter class is " + given + ", but this node serves class " + Shape::kClass +
              ": the parameter file is that of another board node");
    }
    return required;
  }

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
        get_logger(), *get_clock(), 1000, "command refused, %s", shape_->describe(msg).c_str());
      return;
    }
    send(*frames);
  }

  const RequiredParams required_;
  BoardSender link_;
  std::unique_ptr<Shape> shape_;
  std::unique_ptr<NodeGuard> guard_;
  typename rclcpp::Subscription<Command>::SharedPtr commands_;
};

}  // namespace rover_actuators
