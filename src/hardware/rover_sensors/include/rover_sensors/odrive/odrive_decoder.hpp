// One ODrive (shoulder or elbow), the reading side: each heartbeat to its odrive_status topic with
// whether the axis is ready, and once more when a ready axis has gone silent. The heartbeat layout,
// the ready state and the timeout come from configs/can/boards.yaml (class odrive).
#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_can_bus/codec/board_params.hpp"
#include "rover_can_bus/codec/odrive.hpp"
#include "rover_msgs/msg/can_frame.hpp"
#include "rover_msgs/msg/odrive_status.hpp"
#include "rover_sensors/odrive/odrive_logic.hpp"
#include "rover_sensors/shared/frame_params.hpp"
#include "rover_sensors/stm32_blackpill/board_decoder.hpp"

namespace rover_sensors
{

// The ODrive of parameter device. Its node starts only when the board is attached: with one ODrive,
// the launch is given that board alone (boards:=shoulder).
//
// Example: in BoardSensorNode, for the board class odrive with device shoulder:
//   OdriveDecoder decoder(*this);
//   decoder.read_types();      // the type of the heartbeat frame
class OdriveDecoder : public OneBoardDecoder
{
public:
  explicit OdriveDecoder(rclcpp::Node & node)
  : OneBoardDecoder(node), node_(node), readiness_(read_config(node))
  {
    // both ODrives were one node with a list of axes in use: now a node is one ODrive
    codec::removed_param(node, "active_axes", "boards:= of the launch, one node per ODrive");
    const RequiredParams required(node, "odrive");
    // which of the two axes of arm_position_commands this ODrive is: its actuator node reads it,
    // this node checks it where the file gives it
    if (required.given("axis")) {
      required.integer("axis", 1, static_cast<int64_t>(codec::kAxes));
    }
    const double check = node.declare_parameter<double>("check_period", 0.5);
    if (!(check >= 0.001 && check <= 60.0)) {
      throw std::invalid_argument("parameter check_period must be 0.001 to 60 s");
    }
    status_ = node.create_publisher<rover_msgs::msg::OdriveStatus>(
      codec::device_topic(
        node.declare_parameter<std::string>("status_topic", "hw/arm/{device}/odrive_status"),
        boards().front()),
      codec::depth_param(node, "status_depth", 100));
    timer_ = node.create_wall_timer(std::chrono::duration<double>(check), [this]() {tick();});
  }

  std::vector<uint8_t> read_types() const override {return {heartbeat_type_};}

  std::optional<bool> decode(std::size_t, const rover_msgs::msg::CanFrame & msg) override
  {
    if (msg.type != heartbeat_type_) {
      return std::nullopt;
    }
    const auto reading =
      readiness_.heartbeat(codec::frame_data(msg), msg.length, codec::steady_seconds());
    if (!reading) {
      return false;
    }
    publish(*reading, msg.header.stamp);
    return true;
  }

private:
  OdriveReadingConfig read_config(rclcpp::Node & node)
  {
    const RequiredParams required(node, "odrive");
    OdriveReadingConfig c;
    heartbeat_type_ =
      static_cast<uint8_t>(required.integer("heartbeat.type", 0, required.type_max()));
    c.heartbeat_error = required.field("heartbeat.axis_error");
    c.heartbeat_state = required.field("heartbeat.axis_state");
    c.heartbeat_result = required.field("heartbeat.procedure_result");
    c.closed_loop_state =
      static_cast<uint32_t>(required.integer("closed_loop_state", 0, UINT32_MAX));
    c.success_result = static_cast<uint32_t>(required.integer("success_result", 0, UINT32_MAX));
    c.heartbeat_timeout = required.value<double>("heartbeat_timeout");
    if (!(c.heartbeat_timeout > 0.0 && c.heartbeat_timeout <= 60.0)) {
      throw std::invalid_argument("parameter heartbeat_timeout must be above 0, at most 60 s");
    }
    return c;
  }

  using Stamp = rover_msgs::msg::OdriveStatus::_header_type::_stamp_type;

  void publish(const AxisReading & reading, const Stamp & stamp)
  {
    rover_msgs::msg::OdriveStatus out;
    out.header.stamp = stamp;
    out.axis = boards().front();
    out.axis_error = reading.status.error;
    out.axis_state = reading.status.state;
    out.procedure_result = reading.status.result;
    out.ready = reading.ready;
    out.heartbeat_lost = reading.heartbeat_lost;
    status_->publish(out);
  }

  void tick()
  {
    if (const auto reading = readiness_.check(codec::steady_seconds())) {
      publish(*reading, node_.now());
    }
  }

  rclcpp::Node & node_;
  uint8_t heartbeat_type_ = 0;  // set by read_config, before readiness_ is built
  OdriveReadiness readiness_;
  rclcpp::Publisher<rover_msgs::msg::OdriveStatus>::SharedPtr status_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rover_sensors
