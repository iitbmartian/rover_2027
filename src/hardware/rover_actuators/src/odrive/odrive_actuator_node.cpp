// The shoulder and elbow ODrives, the sending side: arm_position_commands (joint rad) to CANSimple
// frames. Whether an axis is ready comes from odrive_status, which rover_sensors publishes.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_actuators/odrive/odrive_logic.hpp"
#include "rover_actuators/shared/frame_params.hpp"
#include "rover_actuators/shared/node_guard.hpp"
#include "rover_actuators/shared/required_params.hpp"
#include "rover_can/codec/decoder_diagnostics.hpp"
#include "rover_can/codec/odrive_params.hpp"
#include "rover_msgs/msg/arm_command.hpp"
#include "rover_msgs/msg/can_frame.hpp"
#include "rover_msgs/msg/odrive_status.hpp"

namespace rover_actuators
{

using rover_msgs::msg::ArmCommand;
using rover_msgs::msg::CanFrame;
using rover_msgs::msg::OdriveStatus;

class OdriveActuatorNode : public rclcpp::Node
{
public:
  explicit OdriveActuatorNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("odrive_actuator", options), required_(*this, "odrive")
  {
    const auto given = required_.value<std::string>("class");
    if (given != "odrive") {
      throw std::invalid_argument(
              "parameter class is " + given + ", but this node serves class odrive: the parameter "
              "file is that of another board node");
    }
    devices_ = required_.value<std::vector<std::string>>("devices");
    if (devices_.size() != kAxes) {
      throw std::invalid_argument("parameter devices must name two boards");
    }
    const OdriveConfig config = read_config();
    arm_ = std::make_unique<OdriveArm>(config);
    heartbeat_timeout_ = config.heartbeat_timeout;
    active_ = config.active;
    diagnostics_ = std::make_unique<codec::DecoderDiagnostics>(*this, devices_);
    const double retry = declare_parameter<double>("start_retry_period", 0.5);
    if (!(retry >= 0.001 && retry <= 60.0)) {
      throw std::invalid_argument("parameter start_retry_period must be 0.001 to 60 s");
    }

    node_ids_ = config.node_ids;
    const auto tx_pattern = declare_parameter<std::string>("tx_topic", "can/{device}/tx");
    const auto tx_qos = required_.depth("tx_depth");
    for (std::size_t i = 0; i < kAxes; ++i) {
      if (active_[i]) {
        // each frame goes to the topic of its own board: the driver refuses another node's id
        tx_[i] = create_publisher<CanFrame>(codec::device_topic(tx_pattern, devices_[i]), tx_qos);
      }
    }
    status_ = create_subscription<OdriveStatus>(
      declare_parameter<std::string>("status_topic", "odrive_status"),
      required_.depth("status_depth"),
      [this](OdriveStatus::ConstSharedPtr msg) {on_status(*msg);});
    guard_ = std::make_unique<NodeGuard>(
      required_, [this]() {stop();}, [this]() {
        for (std::size_t i = 0; i < kAxes; ++i) {
          if (active_[i]) {
            ++diagnostics_->board(i).refused;
          }
        }
      });
    commands_ = create_subscription<ArmCommand>(
      declare_parameter<std::string>("command_topic", "arm_position_commands"),
      required_.depth("command_depth"),
      [this](ArmCommand::ConstSharedPtr msg) {on_command(*msg);});
    timer_ = create_wall_timer(std::chrono::duration<double>(retry), [this]() {tick();});
    started_ = codec::steady_seconds();
  }

private:
  std::array<double, kAxes> pair_param(
    const std::string & name, const std::array<double, kAxes> & fallback)
  {
    const auto values = declare_parameter<std::vector<double>>(
      name, std::vector<double>(fallback.begin(), fallback.end()));
    if (values.size() != kAxes || !std::isfinite(values[0]) || !std::isfinite(values[1])) {
      throw std::invalid_argument("parameter " + name + " must be two numbers");
    }
    return {values[0], values[1]};
  }

  uint32_t value_param(const std::string & name)
  {
    return static_cast<uint32_t>(required_.integer(name, 0, UINT32_MAX));
  }

  // A pair that configs/ gives: no default.
  std::array<double, kAxes> required_pair(const std::string & name)
  {
    const auto values = required_.value<std::vector<double>>(name);
    if (values.size() != kAxes || !std::isfinite(values[0]) || !std::isfinite(values[1])) {
      throw std::invalid_argument("parameter " + name + " must be two numbers");
    }
    return {values[0], values[1]};
  }

  OdriveConfig read_config()
  {
    OdriveConfig c;
    c.active = codec::active_axes_param(*this);

    const auto ids = required_.value<std::vector<int64_t>>("node_ids");
    const int64_t largest = required_.node_id_max();
    if (ids.size() != kAxes ||
      std::any_of(ids.begin(), ids.end(), [largest](int64_t id) {return id < 0 || id > largest;}) ||
      ids[0] == ids[1])
    {
      throw std::invalid_argument(
              "parameter node_ids must be two different ids, 0 to " + std::to_string(largest));
    }
    c.node_ids = {static_cast<uint8_t>(ids[0]), static_cast<uint8_t>(ids[1])};

    c.gear_ratios = required_pair("gear_ratios");
    c.zero_offsets_turns = required_pair("zero_offsets_turns");
    c.max_velocity = pair_param("max_velocity", c.max_velocity);
    c.min_position = pair_param("min_position", c.min_position);
    c.max_position = pair_param("max_position", c.max_position);
    for (std::size_t i = 0; i < kAxes; ++i) {
      if (c.max_velocity[i] < 0.0 || c.max_position[i] < c.min_position[i]) {
        throw std::invalid_argument(
                "parameter max_velocity must not be negative "
                "and max_position not below min_position");
      }
    }
    codec::removed_param(
      *this, "directions", "<board>.invert of each axis in directions.yaml");
    for (std::size_t i = 0; i < kAxes; ++i) {
      const bool invert = required_.value<bool>(devices_[i] + ".invert");
      c.directions[i] = invert ? -1.0 : 1.0;
    }
    for (std::size_t i = 0; i < kAxes; ++i) {
      if (!(c.gear_ratios[i] > 0.0)) {
        throw std::invalid_argument("parameter gear_ratios must be above zero");
      }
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
    c.mode_resend_period = declare_parameter<double>("mode_resend_period", 1.0);
    if (!(c.mode_resend_period >= 0.0 && c.mode_resend_period <= 60.0)) {
      throw std::invalid_argument("parameter mode_resend_period must be 0 to 60 s");
    }
    return c;
  }

  void send(const std::vector<OutFrame> & frames)
  {
    for (const OutFrame & frame : frames) {
      for (std::size_t i = 0; i < kAxes; ++i) {
        if (tx_[i] && frame.spec.node_id == node_ids_[i]) {
          tx_[i]->publish(can_message(frame, now()));
        }
      }
    }
  }

  void report(std::size_t axis, Change change, bool silent)
  {
    const AxisStatus & status = arm_->status(axis);
    if (change == Change::kBecameReady) {
      RCLCPP_INFO(get_logger(), "bldc %zu ready", axis + 1);
    } else if (change == Change::kLostReady) {
      guard_->need_zero();  // when it is back, the arm does not start moving by itself
      // at most once a second for each axis: a noisy line flips the state many times a second
      const double now = codec::steady_seconds();
      if (now - warned_[axis] >= 1.0) {
        warned_[axis] = now;
        RCLCPP_WARN(
          get_logger(),
            "bldc %zu no longer ready%s: axis_state=%u axis_error=%u procedure_result=%u",
          axis + 1, silent ? ", heartbeat stopped" : "", status.state, status.error,
          status.result);
      }
    }
  }

  // Once for every active axis that never had a status: no command moves the arm then.
  void warn_unheard()
  {
    if (codec::steady_seconds() - started_ < kStatusExpected) {
      return;
    }
    for (std::size_t i = 0; i < kAxes; ++i) {
      if (active_[i] && !heard_[i] && !unheard_warned_[i]) {
        unheard_warned_[i] = true;
        RCLCPP_WARN(
          get_logger(), "no %s for active axis '%s' yet, arm commands stay refused: is its ODrive "
          "silent, or do active_axes or devices differ between arm.yaml of rover_actuators and of "
          "rover_sensors?", status_->get_topic_name(), devices_[i].c_str());
      }
    }
  }

  void tick()
  {
    for (std::size_t i = 0; i < kAxes; ++i) {
      if (active_[i]) {
        report(i, arm_->check(i, codec::steady_seconds()), true);
      }
    }
    warn_unheard();
    send(arm_->start_frames());
  }

  void on_status(const OdriveStatus & msg)
  {
    // from the stamp, not the arrival: a status that waited while this process stalled is old
    const double age =
      (now() - rclcpp::Time(msg.header.stamp, get_clock()->get_clock_type())).seconds();
    bool known = false;
    for (std::size_t i = 0; i < kAxes; ++i) {
      if (active_[i] && devices_[i] == msg.axis) {
        known = heard_[i] = true;
        if (age > heartbeat_timeout_) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000, "odrive_status of '%s' is stamped %.2f s ago, it "
            "does not count as fresh", msg.axis.c_str(), age);
        }
        const AxisStatus status{msg.axis_error, msg.axis_state, msg.procedure_result};
        const bool ready = msg.ready && !msg.heartbeat_lost;
        report(
          i, arm_->status(i, status, ready, codec::steady_seconds(), age), msg.heartbeat_lost);
      }
    }
    if (!known && unknown_.size() < kAxes * 2 && unknown_.insert(msg.axis).second) {
      RCLCPP_WARN(
        get_logger(), "%s names axis '%s', which is not an active axis here: active_axes or "
        "devices differ between arm.yaml of rover_actuators and of rover_sensors",
        status_->get_topic_name(), msg.axis.c_str());
    }
  }

  // Velocity zero on both axes, the motors stay powered so that the arm holds: all an e-stop does
  // here.
  void stop() {apply(ArmTarget{false, {}, {}});}

  void on_command(const ArmCommand & msg)
  {
    ArmTarget target;
    target.position_control = msg.pos_vel;
    target.position = {msg.pos1, msg.pos2};
    target.velocity = {msg.vel1, msg.vel2};
    const bool zero = !msg.pos_vel && msg.vel1 == 0.0 && msg.vel2 == 0.0;
    if (!guard_->pass(zero, msg.header)) {
      return;
    }
    apply(target);
  }

  void apply(const ArmTarget & target)
  {
    std::vector<OutFrame> frames;
    const Refusal refusal = arm_->command(target, codec::steady_seconds(), frames);
    if (refusal != Refusal::kNone) {
      for (std::size_t i = 0; i < kAxes; ++i) {
        if (active_[i]) {
          ++diagnostics_->board(i).refused;
        }
      }
    }
    if (refusal == Refusal::kNotReady) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000, "command dropped, not every active axis is ready");
    } else if (refusal == Refusal::kOutOfLimit) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "command refused, a speed or position is outside max_velocity "
        "or min_position..max_position");
    } else if (refusal == Refusal::kBadValue) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000, "command refused, a value is not finite or out of range");
    }
    send(frames);
  }

  static constexpr double kStatusExpected = 5.0;  // s after the start

  const RequiredParams required_;
  double heartbeat_timeout_ = 0.0;
  double started_ = 0.0;
  std::array<bool, kAxes> heard_{};
  std::array<bool, kAxes> unheard_warned_{};
  std::array<double, kAxes> warned_{-1e9, -1e9};  // time of the last "no longer ready" of an axis
  std::set<std::string> unknown_;  // axis names already warned about
  std::unique_ptr<codec::DecoderDiagnostics> diagnostics_;
  std::unique_ptr<OdriveArm> arm_;
  std::unique_ptr<NodeGuard> guard_;
  std::array<bool, kAxes> active_{};
  std::vector<std::string> devices_;
  std::array<rclcpp::Publisher<CanFrame>::SharedPtr, kAxes> tx_;
  std::array<uint8_t, kAxes> node_ids_{};
  rclcpp::Subscription<OdriveStatus>::SharedPtr status_;
  rclcpp::Subscription<ArmCommand>::SharedPtr commands_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rover_actuators

RCLCPP_COMPONENTS_REGISTER_NODE(rover_actuators::OdriveActuatorNode)
