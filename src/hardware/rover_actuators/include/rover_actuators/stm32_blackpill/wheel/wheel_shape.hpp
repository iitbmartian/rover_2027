// The command shape of one wheel board (class wheel): a JointState with the duty of the board's two
// joints becomes one motors frame with the next sequence number, and a board that can_manager
// reports not answering is sent no duty. A shape plugs into ShapeActuator; there is one node per
// wheel board.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_actuators/shared/board_sender.hpp"
#include "rover_actuators/stm32_blackpill/wheel/motor_frame_codec.hpp"
#include "rover_actuators/stm32_blackpill/wheel/silent_boards.hpp"
#include "rover_msgs/msg/board_health.hpp"
#include "rover_msgs/msg/can_health.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace rover_actuators
{

// Example: ShapeActuator<WheelShape> with parameter device fr is the node fr_actuator: it reads
// hw/drive/fr/duty, the joints fr_drive and fr_steer, and sends can/fr/tx. The shape reads
// motors.*, health_timeout and command_timeout, which have to be set (RequiredParams), and declares
// health_topics. A command with one of the two joints missing, or a duty that is not finite or
// outside -1..1, is refused: nothing is sent. drive_actuator checks all eight joints before it
// sends any of the four boards a duty, so no wheel is driven while another one is refused. A board
// that is silent in a report younger than health_timeout is sent no duty, the command is counted in
// `refused`, and its sequence number stands still until it answers again. A brake that the node
// hears (obey_brake of its guard, false in wheels.yaml: drive_actuator passes the braking effort)
// sends the board a zero duty. After command_timeout without a command (the first one starts the
// clock) the diagnostics warn. drive.invert and steer.invert (directions.yaml, false when not set)
// send that motor the opposite duty, on top of the sign the board firmware applies.
class WheelShape
{
public:
  using Command = sensor_msgs::msg::JointState;
  static constexpr const char * kClass = "wheel";
  static constexpr const char * kTopic = "hw/drive/{device}/duty";
  static constexpr const char * kTopicParameter = "duty_topic";

  // The one board: parameters device and node_id.
  static std::vector<Board> boards(const RequiredParams & required) {return single_board(required);}

  // types, lengths, offsets and scales of the motors frame: configs/can/classes/wheel.yaml
  WheelShape(const RequiredParams & required, BoardSender & link)
  : node_(required.node()), link_(link), wheel_(link.name()),
    codec_(required.message("motors", {"drive", "steer", "sequence"})),
    silent_(1, required.seconds("health_timeout")),
    command_timeout_(required.seconds("command_timeout")),
    drive_sign_(node_.declare_parameter<bool>("drive.invert", false) ? -1.0 : 1.0),
    steer_sign_(node_.declare_parameter<bool>("steer.invert", false) ? -1.0 : 1.0)
  {
    if (drive_sign_ < 0.0 || steer_sign_ < 0.0) {
      RCLCPP_WARN(
        node_.get_logger(), "%s: inverted by directions.yaml: drive %s, steer %s", wheel_.c_str(),
        drive_sign_ < 0.0 ? "yes" : "no", steer_sign_ < 0.0 ? "yes" : "no");
    }
    if (!link_.beating()) {
      throw std::invalid_argument("parameter heartbeat.period must be above zero");
    }
    link_.status(
      [this](std::size_t, DiagnosticStatus & status) {report(status);});
    // can_manager's report is latched; a latched topic cannot go through intra process comms
    rclcpp::SubscriptionOptions latched;
    latched.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    const auto topics = node_.declare_parameter<std::vector<std::string>>(
      "health_topics", {"can/health", "can/can1/health"});  // one can_manager for each bus
    for (const auto & topic : topics) {
      health_.push_back(
        node_.create_subscription<CanHealth>(
          topic, rclcpp::QoS(1).reliable().transient_local(),
          [this](CanHealth::ConstSharedPtr msg) {on_health(*msg);}, latched));
    }
  }

  WheelShape(const WheelShape &) = delete;
  WheelShape & operator=(const WheelShape &) = delete;

  // The first command starts the clock of command_timeout; refused ones count too.
  void received(const Command &) {command_time_ = rover_can::codec::steady_seconds();}

  // Both duties of the board are there and zero.
  bool zero(const Command & msg) const
  {
    WheelDuty duty;
    return codec_.read(msg.name, msg.effort, wheel_, duty).empty() &&
           duty.drive == 0.0 && duty.steer == 0.0;
  }

  // nullopt when a joint is missing or a duty is not finite or outside -1..1: nothing is sent then.
  // Empty while the board is held back.
  std::optional<Frames> frames(const Command & msg)
  {
    WheelDuty duty;
    if (!codec_.read(msg.name, msg.effort, wheel_, duty).empty()) {
      return std::nullopt;
    }
    if (silent_.held(0, rover_can::codec::steady_seconds())) {
      ++link_.counts().refused;  // a board that is restarting or does not answer is sent no duty
      return Frames{};           // until can_manager sees its heartbeat reply again (HEALTHY)
    }
    duty.drive *= drive_sign_;
    duty.steer *= steer_sign_;
    return alone(motors(duty)).value_or(Frames{});
  }

  // Zero duty, held back or not: all a brake does here.
  Frames stop() {return alone(motors(WheelDuty{})).value_or(Frames{});}

  std::string describe(const Command & msg) const
  {
    WheelDuty duty;
    return codec_.read(msg.name, msg.effort, wheel_, duty);
  }

private:
  using CanHealth = rover_msgs::msg::CanHealth;
  using BoardHealth = rover_msgs::msg::BoardHealth;
  using DiagnosticStatus = diagnostic_msgs::msg::DiagnosticStatus;

  // The motors frame with the next sequence number. nullopt when a value does not fit.
  std::optional<OutFrame> motors(const WheelDuty & duty)
  {
    const auto & message = codec_.message();
    const auto data = codec_.frame(duty, sequence_);
    if (!data) {
      RCLCPP_ERROR_THROTTLE(
        node_.get_logger(), *node_.get_clock(), 1000, "node %u type %u: value does not fit",
        link_.node_id(), message.type);
      return std::nullopt;
    }
    return OutFrame{{link_.node_id(), message.type, message.length}, *data};
  }

  void on_health(const CanHealth & msg)
  {
    silent_.heard(rover_can::codec::steady_seconds());
    for (const auto & board : msg.boards) {  // a report lists the boards of its bus only
      if (board.name == wheel_) {
        silent_.set(
          0, board.state == BoardHealth::UNHEALTHY || board.state == BoardHealth::LOST ||
          board.state == BoardHealth::STOPPED);
      }
    }
  }

  // only after a first command: a stack that nothing drives yet is quiet
  void report(DiagnosticStatus & status)
  {
    if (command_time_ && rover_can::codec::steady_seconds() - *command_time_ > command_timeout_) {
      status.level = DiagnosticStatus::WARN;
      status.message = "duty command silent";
    }
  }

  rclcpp::Node & node_;
  BoardSender & link_;
  std::string wheel_;  // the board's name, the first part of its joint names
  MotorFrameCodec codec_;
  SilentBoards silent_;
  double command_timeout_;
  double drive_sign_;  // -1: drive.invert
  double steer_sign_;  // -1: steer.invert
  uint8_t sequence_ = 0;                // of the last motors frame
  std::optional<double> command_time_;  // of the newest duty command
  std::vector<rclcpp::Subscription<CanHealth>::SharedPtr> health_;
};

}  // namespace rover_actuators
