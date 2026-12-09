// The command shape of the four wheel boards (class wheel): one JointState of eight duties becomes one
// motors frame for each board, the sequence number of each board counts on its own, and a board that
// can_manager reports not answering is sent no duty. A shape plugs into BoardActuatorNode.
#pragma once

#include <array>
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
#include "rover_can/codec/wheels.hpp"
#include "rover_msgs/msg/board_health.hpp"
#include "rover_msgs/msg/can_health.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace rover_actuators
{

// Example: BoardActuatorNode<WheelShape> is the wheel node. The shape reads motors.*, node_id.<wheel>,
// health_timeout and command_timeout, which have to be set (RequiredParams), and declares
// health_topics. The boards are fr, fl, br, bl, in the order of the duty. A command with a joint
// missing or a duty that is not finite or outside -1..1 is refused whole: three wheels sent and one
// dropped would drive the rover sideways. A board that is silent in a report younger than
// health_timeout is sent no duty, the command is counted for it in `refused`, and its sequence
// number stands still until it answers again. An e-stop that the node hears (obey_estop of its
// guard, false in wheels.yaml: drive_actuator passes the braking effort) sends every board a zero
// duty. After command_timeout without a command (the first one starts the clock) the diagnostics
// warn.
class WheelShape
{
public:
  using Command = sensor_msgs::msg::JointState;
  static constexpr const char * kClass = "wheel";
  static constexpr const char * kTopic = "hw/drive/duty";
  static constexpr const char * kTopicParameter = "duty_topic";

  // The four wheel boards: node_id.<wheel>, 0 to the largest id of the bus.
  static std::vector<Board> boards(const RequiredParams & required)
  {
    std::vector<Board> found;
    for (const char * wheel : rover_can::codec::kWheelNames) {
      const auto id = required.integer(std::string("node_id.") + wheel, 0, required.node_id_max());
      found.push_back({wheel, static_cast<uint8_t>(id)});
    }
    return found;
  }

  // types, lengths, offsets and scales of the motors frame: configs/can/classes/wheel.yaml
  WheelShape(const RequiredParams & required, BoardSender & link)
  : node_(required.node()), link_(link),
    codec_(required.message("motors", {"drive", "steer", "sequence"})),
    silent_(kWheels, required.seconds("health_timeout")),
    command_timeout_(required.seconds("command_timeout"))
  {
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

  // Every one of the eight duties is there and zero.
  bool zero(const Command & msg) const
  {
    Duties duties;
    if (!codec_.read(msg.name, msg.effort, duties).empty()) {
      return false;
    }
    for (const WheelDuty & duty : duties) {
      if (duty.drive != 0.0 || duty.steer != 0.0) {
        return false;
      }
    }
    return true;
  }

  // nullopt when a joint is missing or a duty is not finite or outside -1..1: nothing is sent then.
  // Empty when every board is held back.
  std::optional<Frames> frames(const Command & msg)
  {
    Duties duties;
    if (!codec_.read(msg.name, msg.effort, duties).empty()) {
      return std::nullopt;
    }
    Frames out;
    const double now = rover_can::codec::steady_seconds();
    for (std::size_t i = 0; i < kWheels; ++i) {
      if (silent_.held(i, now)) {
        ++link_.counts(i).refused;  // a board that is restarting or does not answer is sent no duty
        continue;                   // until can_manager sees its heartbeat reply again (HEALTHY)
      }
      if (const auto frame = motors(i, duties[i])) {
        out.push_back({i, *frame});
      }
    }
    return out;
  }

  // Zero duty for every board, held back or not: all an e-stop does here.
  Frames stop()
  {
    Frames out;
    for (std::size_t i = 0; i < kWheels; ++i) {
      if (const auto frame = motors(i, WheelDuty{})) {
        out.push_back({i, *frame});
      }
    }
    return out;
  }

  std::string describe(const Command & msg) const
  {
    Duties duties;
    return codec_.read(msg.name, msg.effort, duties);
  }

private:
  using CanHealth = rover_msgs::msg::CanHealth;
  using BoardHealth = rover_msgs::msg::BoardHealth;
  using DiagnosticStatus = diagnostic_msgs::msg::DiagnosticStatus;

  static constexpr std::size_t kWheels = rover_can::codec::kWheels;

  // The motors frame of one board with the next sequence number. nullopt when a value does not fit.
  std::optional<OutFrame> motors(std::size_t board, const WheelDuty & duty)
  {
    const auto & message = codec_.message();
    const auto data = codec_.frame(duty, sequence_[board]);
    if (!data) {
      RCLCPP_ERROR_THROTTLE(
        node_.get_logger(), *node_.get_clock(), 1000, "node %u type %u: value does not fit",
        link_.node_id(board), message.type);
      return std::nullopt;
    }
    return OutFrame{{link_.node_id(board), message.type, message.length}, *data};
  }

  void on_health(const CanHealth & msg)
  {
    silent_.heard(rover_can::codec::steady_seconds());
    for (std::size_t i = 0; i < kWheels; ++i) {
      for (const auto & board : msg.boards) {  // a report lists the boards of its bus only
        if (board.name == rover_can::codec::kWheelNames[i]) {
          silent_.set(
            i, board.state == BoardHealth::UNHEALTHY || board.state == BoardHealth::LOST ||
            board.state == BoardHealth::STOPPED);
        }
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
  MotorFrameCodec codec_;
  SilentBoards silent_;
  double command_timeout_;
  std::array<uint8_t, kWheels> sequence_{};  // of the last motors frame of each board
  std::optional<double> command_time_;       // of the newest duty command
  std::vector<rclcpp::Subscription<CanHealth>::SharedPtr> health_;
};

}  // namespace rover_actuators
