// The sending side of one ODrive axis (class odrive): its part of arm_position_commands (joint rad)
// to CANSimple frames on can/<board>/tx. Whether the axis is ready comes from
// hw/arm/<board>/odrive_status, which rover_sensors publishes. BoardActuatorNode makes one for a
// node of class odrive: shoulder_actuator and elbow_actuator each serve one axis.
#pragma once

#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_actuators/odrive/odrive_logic.hpp"
#include "rover_actuators/shared/board_actuator.hpp"
#include "rover_actuators/shared/frame_params.hpp"
#include "rover_actuators/shared/node_guard.hpp"
#include "rover_actuators/shared/required_params.hpp"
#include "rover_can_bus/codec/decoder_diagnostics.hpp"
#include "rover_msgs/msg/arm_command.hpp"
#include "rover_msgs/msg/can_frame.hpp"
#include "rover_msgs/msg/odrive_status.hpp"

namespace rover_actuators
{

// Example: the node shoulder_actuator, parameters class odrive, device shoulder, axis 1, makes
//   OdriveActuator actuator(required);   // pos1 and vel1 of arm_position_commands, can/shoulder/tx
// Parameters that have to be set (RequiredParams): device, node_id, axis (1: pos1 and vel1 of
// ArmCommand, 2: pos2 and vel2), gear_ratio, zero_offset_turns, heartbeat_timeout, the frames
// axis_state, controller_mode, input_pos and input_vel, the states closed_loop_state,
// position_mode, velocity_mode and passthrough_input, <device>.invert (directions.yaml), the
// guard's settings, tx_depth, status_depth and command_depth. <device>.max_velocity,
// <device>.min_position and <device>.max_position (arm.yaml) are the limits, 0: none.
// The axis is judged alone: the other axis not ready or outside its limits refuses nothing here.
// Safety: an engaged brake (obey_brake) sends velocity zero, the motor stays powered and the arm
// holds; a lost axis needs a zero command before it moves again.
class OdriveActuator : public BoardActuator
{
public:
  explicit OdriveActuator(const RequiredParams & required)
  : node_(required.node()), required_(required)
  {
    for (const char * gone : {"node_ids", "devices", "gear_ratios", "zero_offsets_turns"}) {
      codec::removed_param(node_, gone, "its value for this axis alone, without the s");
    }
    codec::removed_param(node_, "active_axes", "the boards to start with boards:= of the launch");
    for (const char * gone : {"max_velocity", "min_position", "max_position"}) {
      codec::removed_param(node_, gone, std::string("<board>.") + gone + " in arm.yaml");
    }
    codec::removed_param(node_, "directions", "<board>.invert in directions.yaml");
    device_ = codec::device_param(node_);
    axis_ = static_cast<int>(required.integer("axis", 1, 2));
    const OdriveConfig config = read_config();
    odrive_ = std::make_unique<OdriveAxis>(config);
    heartbeat_timeout_ = config.heartbeat_timeout;
    diagnostics_ = std::make_unique<codec::DecoderDiagnostics>(node_, std::vector{device_});
    const double retry = node_.declare_parameter<double>("start_retry_period", 0.5);
    if (!(retry >= 0.001 && retry <= 60.0)) {
      throw std::invalid_argument("parameter start_retry_period must be 0.001 to 60 s");
    }
    tx_ = node_.create_publisher<rover_msgs::msg::CanFrame>(
      codec::device_topic(
        node_.declare_parameter<std::string>("tx_topic", "can/{device}/tx"), device_),
      required.depth("tx_depth"));
    status_ = node_.create_subscription<OdriveStatus>(
      codec::device_topic(
        node_.declare_parameter<std::string>("status_topic", "hw/arm/{device}/odrive_status"),
        device_),
      required.depth("status_depth"),
      [this](OdriveStatus::ConstSharedPtr msg) {on_status(*msg);});
    guard_ = std::make_unique<NodeGuard>(
      required, [this]() {stop();}, [this]() {++diagnostics_->board(0).refused;});
    commands_ = node_.create_subscription<ArmCommand>(
      node_.declare_parameter<std::string>("command_topic", "arm_position_commands"),
      required.depth("command_depth"),
      [this](ArmCommand::ConstSharedPtr msg) {on_command(*msg);});
    timer_ = node_.create_wall_timer(std::chrono::duration<double>(retry), [this]() {tick();});
    started_ = codec::steady_seconds();
  }

private:
  using ArmCommand = rover_msgs::msg::ArmCommand;
  using OdriveStatus = rover_msgs::msg::OdriveStatus;

  static constexpr double kStatusExpected = 5.0;  // s after the start

  uint32_t value_param(const std::string & name) const
  {
    return static_cast<uint32_t>(required_.integer(name, 0, UINT32_MAX));
  }

  // A number configs/ gives: no default.
  double finite(const std::string & name) const
  {
    const double value = required_.value<double>(name);
    if (!std::isfinite(value)) {
      throw std::invalid_argument("parameter " + name + " must be a number");
    }
    return value;
  }

  // A limit of arm.yaml, 0: none.
  double limit(const std::string & name) const
  {
    const double value = node_.declare_parameter<double>(device_ + "." + name, 0.0);
    if (!std::isfinite(value)) {
      throw std::invalid_argument("parameter " + device_ + "." + name + " must be a number");
    }
    return value;
  }

  OdriveConfig read_config() const
  {
    OdriveConfig c;
    c.node_id = static_cast<uint8_t>(required_.integer("node_id", 0, required_.node_id_max()));
    c.gear_ratio = finite("gear_ratio");
    if (!(c.gear_ratio > 0.0)) {
      throw std::invalid_argument("parameter gear_ratio must be above zero");
    }
    c.zero_offset_turns = finite("zero_offset_turns");
    c.direction = required_.value<bool>(device_ + ".invert") ? -1.0 : 1.0;
    c.max_velocity = limit("max_velocity");
    c.min_position = limit("min_position");
    c.max_position = limit("max_position");
    if (c.max_velocity < 0.0 || c.max_position < c.min_position) {
      throw std::invalid_argument(
              "parameter " + device_ + ".max_velocity must not be negative and " + device_ +
              ".max_position not below min_position");
    }

    c.axis_state = frame_param(required_, "axis_state", 0);
    c.requested_state = command_field(required_, "axis_state.state", c.axis_state);
    c.controller_mode = frame_param(required_, "controller_mode", 0);
    c.control_mode = command_field(required_, "controller_mode.control_mode", c.controller_mode);
    c.input_mode = command_field(required_, "controller_mode.input_mode", c.controller_mode);
    c.input_pos = frame_param(required_, "input_pos", 0);
    c.position = command_field(required_, "input_pos.position", c.input_pos);
    c.velocity_ff = command_field(required_, "input_pos.velocity_ff", c.input_pos);
    c.input_vel = frame_param(required_, "input_vel", 0);
    c.velocity = command_field(required_, "input_vel.velocity", c.input_vel);

    c.closed_loop_state = value_param("closed_loop_state");
    c.position_mode = value_param("position_mode");
    c.velocity_mode = value_param("velocity_mode");
    c.passthrough_input = value_param("passthrough_input");

    c.heartbeat_timeout = required_.value<double>("heartbeat_timeout");
    if (!(c.heartbeat_timeout > 0.0 && c.heartbeat_timeout <= 60.0)) {
      throw std::invalid_argument("parameter heartbeat_timeout must be above 0, at most 60 s");
    }
    c.mode_resend_period = node_.declare_parameter<double>("mode_resend_period", 1.0);
    if (!(c.mode_resend_period >= 0.0 && c.mode_resend_period <= 60.0)) {
      throw std::invalid_argument("parameter mode_resend_period must be 0 to 60 s");
    }
    return c;
  }

  void send(const std::vector<OutFrame> & frames)
  {
    for (const OutFrame & frame : frames) {
      tx_->publish(can_message(frame, node_.now()));
    }
  }

  void report(Change change, bool silent)
  {
    const AxisStatus & status = odrive_->status();
    if (change == Change::kBecameReady) {
      RCLCPP_INFO(node_.get_logger(), "%s ready", device_.c_str());
    } else if (change == Change::kLostReady) {
      guard_->need_zero();  // when it is back, the arm does not start moving by itself
      // at most once a second: a noisy line flips the state many times a second
      const double now = codec::steady_seconds();
      if (now - warned_ >= 1.0) {
        warned_ = now;
        RCLCPP_WARN(
          node_.get_logger(),
          "%s no longer ready%s: axis_state=%u axis_error=%u procedure_result=%u",
          device_.c_str(), silent ? ", heartbeat stopped" : "", status.state, status.error,
          status.result);
      }
    }
  }

  // Once when the axis never had a status: no command moves it then.
  void warn_unheard()
  {
    if (heard_ || unheard_warned_ || codec::steady_seconds() - started_ < kStatusExpected) {
      return;
    }
    unheard_warned_ = true;
    RCLCPP_WARN(
      node_.get_logger(), "no %s for '%s' yet, arm commands stay refused: is its ODrive silent, "
      "or is its sensor node not running?", status_->get_topic_name(), device_.c_str());
  }

  void tick()
  {
    report(odrive_->check(codec::steady_seconds()), true);
    warn_unheard();
    send(odrive_->start_frames());
  }

  void on_status(const OdriveStatus & msg)
  {
    if (msg.axis != device_) {
      if (!unknown_warned_) {
        unknown_warned_ = true;
        RCLCPP_WARN(
          node_.get_logger(), "%s names axis '%s', not this node's board '%s': ignored",
          status_->get_topic_name(), msg.axis.c_str(), device_.c_str());
      }
      return;
    }
    heard_ = true;
    // from the stamp, not the arrival: a status that waited while this process stalled is old
    const double age =
      (node_.now() - rclcpp::Time(msg.header.stamp, node_.get_clock()->get_clock_type())).seconds();
    if (age > heartbeat_timeout_) {
      RCLCPP_WARN_THROTTLE(
        node_.get_logger(), *node_.get_clock(), 5000, "odrive_status of '%s' is stamped %.2f s "
        "ago, it does not count as fresh", msg.axis.c_str(), age);
    }
    const AxisStatus status{msg.axis_error, msg.axis_state, msg.procedure_result};
    const bool ready = msg.ready && !msg.heartbeat_lost;
    report(odrive_->status(status, ready, codec::steady_seconds(), age), msg.heartbeat_lost);
  }

  // Velocity zero, the motor stays powered so that the arm holds: all a brake does here.
  void stop() {apply(AxisTarget{false, 0.0, 0.0});}

  void on_command(const ArmCommand & msg)
  {
    AxisTarget target;
    target.position_control = msg.pos_vel;
    target.position = axis_ == 1 ? msg.pos1 : msg.pos2;
    target.velocity = axis_ == 1 ? msg.vel1 : msg.vel2;
    const bool zero = !target.position_control && target.velocity == 0.0;
    if (!guard_->pass(zero, msg.header)) {
      return;
    }
    apply(target);
  }

  void apply(const AxisTarget & target)
  {
    std::vector<OutFrame> frames;
    const Refusal refusal = odrive_->command(target, codec::steady_seconds(), frames);
    if (refusal != Refusal::kNone) {
      ++diagnostics_->board(0).refused;
    }
    if (refusal == Refusal::kNotReady) {
      RCLCPP_WARN_THROTTLE(
        node_.get_logger(), *node_.get_clock(), 1000, "command dropped, %s is not ready",
        device_.c_str());
    } else if (refusal == Refusal::kOutOfLimit) {
      RCLCPP_WARN_THROTTLE(
        node_.get_logger(), *node_.get_clock(), 1000,
        "command refused, its speed or position is outside %s.max_velocity or "
        "min_position..max_position", device_.c_str());
    } else if (refusal == Refusal::kBadValue) {
      RCLCPP_WARN_THROTTLE(
        node_.get_logger(), *node_.get_clock(), 1000,
        "command refused, a value is not finite or out of range");
    }
    send(frames);
  }

  rclcpp::Node & node_;
  const RequiredParams & required_;
  std::string device_;
  int axis_ = 1;
  double heartbeat_timeout_ = 0.0;
  double started_ = 0.0;
  bool heard_ = false;
  bool unheard_warned_ = false;
  bool unknown_warned_ = false;
  double warned_ = -1e9;  // time of the last "no longer ready"
  std::unique_ptr<codec::DecoderDiagnostics> diagnostics_;
  std::unique_ptr<OdriveAxis> odrive_;
  std::unique_ptr<NodeGuard> guard_;
  rclcpp::Publisher<rover_msgs::msg::CanFrame>::SharedPtr tx_;
  rclcpp::Subscription<OdriveStatus>::SharedPtr status_;
  rclcpp::Subscription<ArmCommand>::SharedPtr commands_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rover_actuators
