// The shoulder and elbow ODrives: arm_position_commands (joint rad) to CANSimple frames.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_actuators/arm_params.hpp"
#include "rover_actuators/decoder_diagnostics.hpp"
#include "rover_actuators/odrive_logic.hpp"
#include "rover_msgs/msg/arm_command.hpp"
#include "rover_msgs/msg/can_frame.hpp"

namespace rover_actuators
{

using rover_msgs::msg::ArmCommand;
using rover_msgs::msg::CanFrame;

namespace
{

double monotonic_now()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

}  // namespace

class OdriveNode : public rclcpp::Node
{
public:
  explicit OdriveNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("odrive", options)
  {
    const OdriveConfig config = read_config();
    arm_ = std::make_unique<OdriveArm>(config);
    active_ = config.active;
    heartbeat_type_ = config.heartbeat_type;

    const auto devices =
      declare_parameter<std::vector<std::string>>("devices", {"shoulder", "elbow"});
    if (devices.size() != kAxes) {
      throw std::invalid_argument("parameter devices must name two boards");
    }
    diagnostics_ = std::make_unique<DecoderDiagnostics>(*this, devices);
    const double retry = declare_parameter<double>("start_retry_period", 0.5);
    if (!(retry >= 0.001 && retry <= 60.0)) {
      throw std::invalid_argument("parameter start_retry_period must be 0.001 to 60 s");
    }

    node_ids_ = config.node_ids;
    const auto rx_pattern = declare_parameter<std::string>("rx_topic", "can/{device}/rx");
    const auto tx_pattern = declare_parameter<std::string>("tx_topic", "can/{device}/tx");
    const auto tx_qos = depth_param(*this, "tx_depth", 100);
    const auto rx_qos = depth_param(*this, "rx_depth", 1000);
    for (std::size_t i = 0; i < kAxes; ++i) {
      if (active_[i]) {
        // each frame goes to the topic of its own board: the driver refuses another node's id
        tx_[i] = create_publisher<CanFrame>(device_topic(tx_pattern, devices[i]), tx_qos);
        rx_[i] = create_subscription<CanFrame>(
          device_topic(rx_pattern, devices[i]), rx_qos,
          [this, i](CanFrame::ConstSharedPtr msg) {on_frame(i, *msg);});
      }
    }
    commands_ = create_subscription<ArmCommand>(
      declare_parameter<std::string>("command_topic", "arm_position_commands"),
      depth_param(*this, "command_depth", 10),
      [this](ArmCommand::ConstSharedPtr msg) {on_command(*msg);});
    timer_ = create_wall_timer(std::chrono::duration<double>(retry), [this]() {tick();});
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

  uint32_t value_param(const std::string & name, uint32_t fallback)
  {
    return static_cast<uint32_t>(int_param(*this, name, fallback, 0, UINT32_MAX));
  }

  OdriveConfig read_config()
  {
    OdriveConfig c;
    const auto axes = declare_parameter<std::vector<int64_t>>("active_axes", {1, 2});
    c.active = {false, false};
    for (const int64_t axis : axes) {
      if (axis < 1 || axis > static_cast<int64_t>(kAxes)) {
        throw std::invalid_argument("active_axes must contain 1 and/or 2");
      }
      c.active[axis - 1] = true;
    }
    if (axes.empty()) {
      throw std::invalid_argument("active_axes must contain 1 and/or 2");
    }

    const auto ids = declare_parameter<std::vector<int64_t>>("node_ids", {6, 7});
    if (ids.size() != kAxes ||
      std::any_of(ids.begin(), ids.end(), [](int64_t id) {return id < 0 || id > 63;}) ||
      ids[0] == ids[1])
    {
      throw std::invalid_argument("parameter node_ids must be two different ids, 0 to 63");
    }
    c.node_ids = {static_cast<uint8_t>(ids[0]), static_cast<uint8_t>(ids[1])};

    c.gear_ratios = pair_param("gear_ratios", c.gear_ratios);
    c.zero_offsets_turns = pair_param("zero_offsets_turns", c.zero_offsets_turns);
    c.directions = pair_param("directions", c.directions);
    for (std::size_t i = 0; i < kAxes; ++i) {
      if (!(c.gear_ratios[i] > 0.0)) {
        throw std::invalid_argument("parameter gear_ratios must be above zero");
      }
      if (c.directions[i] != 1.0 && c.directions[i] != -1.0) {
        throw std::invalid_argument("parameter directions must be 1 or -1");
      }
    }

    c.heartbeat_type = type_param(*this, "heartbeat.type", 1);
    c.heartbeat_error = field_param(*this, "heartbeat.axis_error", 0, "uint32");
    c.heartbeat_state = field_param(*this, "heartbeat.axis_state", 4, "uint8");
    c.heartbeat_result = field_param(*this, "heartbeat.procedure_result", 5, "uint8");

    c.axis_state = frame_param(*this, "axis_state", 0, 7, 4);
    c.requested_state = command_field(*this, "axis_state.state", c.axis_state, 0, "uint32");
    c.controller_mode = frame_param(*this, "controller_mode", 0, 11, 8);
    c.control_mode =
      command_field(*this, "controller_mode.control_mode", c.controller_mode, 0, "uint32");
    c.input_mode =
      command_field(*this, "controller_mode.input_mode", c.controller_mode, 4, "uint32");
    c.input_pos = frame_param(*this, "input_pos", 0, 12, 8);
    c.position = command_field(*this, "input_pos.position", c.input_pos, 0, "float32");
    c.velocity_ff = command_field(*this, "input_pos.velocity_ff", c.input_pos, 4, "int16", 0.001);
    c.input_vel = frame_param(*this, "input_vel", 0, 13, 8);
    c.velocity = command_field(*this, "input_vel.velocity", c.input_vel, 0, "float32");

    c.closed_loop_state = value_param("closed_loop_state", 8);
    c.success_result = value_param("success_result", 0);
    c.position_mode = value_param("position_mode", 3);
    c.velocity_mode = value_param("velocity_mode", 2);
    c.passthrough_input = value_param("passthrough_input", 1);

    c.heartbeat_timeout = declare_parameter<double>("heartbeat_timeout", 0.5);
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
      RCLCPP_WARN(
        get_logger(), "bldc %zu no longer ready%s: axis_state=%u axis_error=%u procedure_result=%u",
        axis + 1, silent ? ", heartbeat stopped" : "", status.state, status.error, status.result);
    }
  }

  void tick()
  {
    for (std::size_t i = 0; i < kAxes; ++i) {
      if (active_[i]) {
        report(i, arm_->check(i, monotonic_now()), true);
      }
    }
    send(arm_->start_frames());
  }

  void on_frame(std::size_t axis, const CanFrame & msg)
  {
    if (msg.type == heartbeat_type_) {
      bool decoded = false;
      const Change change =
        arm_->heartbeat(axis, frame_data(msg), msg.length, monotonic_now(), &decoded);
      ++(decoded ? diagnostics_->board(axis).decoded : diagnostics_->board(axis).ignored);
      report(axis, change, false);
    }
  }

  void on_command(const ArmCommand & msg)
  {
    ArmTarget target;
    target.position_control = msg.pos_vel;
    target.position = {msg.pos1, msg.pos2};
    target.velocity = {msg.vel1, msg.vel2};
    std::vector<OutFrame> frames;
    const Refusal refusal = arm_->command(target, monotonic_now(), frames);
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
    } else if (refusal == Refusal::kBadValue) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000, "command refused, a value is not finite or out of range");
    }
    send(frames);
  }

  std::unique_ptr<DecoderDiagnostics> diagnostics_;
  std::unique_ptr<OdriveArm> arm_;
  std::array<bool, kAxes> active_{};
  uint8_t heartbeat_type_ = 1;
  std::array<rclcpp::Publisher<CanFrame>::SharedPtr, kAxes> tx_;
  std::array<uint8_t, kAxes> node_ids_{};
  std::array<rclcpp::Subscription<CanFrame>::SharedPtr, kAxes> rx_;
  rclcpp::Subscription<ArmCommand>::SharedPtr commands_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rover_actuators

RCLCPP_COMPONENTS_REGISTER_NODE(rover_actuators::OdriveNode)
