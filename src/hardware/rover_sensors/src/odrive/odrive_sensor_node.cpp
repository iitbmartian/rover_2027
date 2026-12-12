// The shoulder and elbow ODrives, the reading side: each heartbeat to odrive_status with whether
// the axis is ready, and once more when a ready axis has gone silent.
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_can/codec/decoder_diagnostics.hpp"
#include "rover_can/codec/odrive_params.hpp"
#include "rover_msgs/msg/can_frame.hpp"
#include "rover_msgs/msg/odrive_status.hpp"
#include "rover_sensors/odrive/odrive_logic.hpp"
#include "rover_sensors/shared/frame_params.hpp"

namespace rover_sensors
{

using rover_msgs::msg::CanFrame;
using rover_msgs::msg::OdriveStatus;

class OdriveSensorNode : public rclcpp::Node
{
public:
  explicit OdriveSensorNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("odrive_sensor", options)
  {
    const OdriveReadingConfig config = read_config();
    readiness_ = std::make_unique<OdriveReadiness>(config);
    active_ = config.active;
    devices_ = RequiredParams(*this, "odrive").value<std::vector<std::string>>("devices");
    if (devices_.size() != kAxes) {
      throw std::invalid_argument("parameter devices must name two boards");
    }
    diagnostics_ = std::make_unique<codec::DecoderDiagnostics>(*this, devices_);
    const double check = declare_parameter<double>("check_period", 0.5);
    if (!(check >= 0.001 && check <= 60.0)) {
      throw std::invalid_argument("parameter check_period must be 0.001 to 60 s");
    }
    status_ = create_publisher<OdriveStatus>(
      declare_parameter<std::string>("status_topic", "odrive_status"),
      codec::depth_param(*this, "status_depth", 100));
    const auto pattern = declare_parameter<std::string>("rx_topic", "can/{device}/rx");
    const auto qos = codec::depth_param(*this, "rx_depth", 1000);
    for (std::size_t i = 0; i < kAxes; ++i) {
      if (active_[i]) {
        rx_[i] = create_subscription<CanFrame>(
          codec::device_topic(pattern, devices_[i]), qos,
          [this, i](CanFrame::ConstSharedPtr msg) {on_frame(i, *msg);});
      }
    }
    timer_ = create_wall_timer(std::chrono::duration<double>(check), [this]() {tick();});
  }

private:
  OdriveReadingConfig read_config()
  {
    const RequiredParams required(*this, "odrive");
    OdriveReadingConfig c;
    c.active = codec::active_axes_param(*this);
    heartbeat_type_ = static_cast<uint8_t>(required.integer("heartbeat.type", 0,
        required.type_max()));
    c.heartbeat_error = required.field("heartbeat.axis_error");
    c.heartbeat_state = required.field("heartbeat.axis_state");
    c.heartbeat_result = required.field("heartbeat.procedure_result");
    c.closed_loop_state = static_cast<uint32_t>(
      required.integer("closed_loop_state", 0, UINT32_MAX));
    c.success_result = static_cast<uint32_t>(required.integer("success_result", 0, UINT32_MAX));
    c.heartbeat_timeout = required.value<double>("heartbeat_timeout");
    if (!(c.heartbeat_timeout > 0.0 && c.heartbeat_timeout <= 60.0)) {
      throw std::invalid_argument("parameter heartbeat_timeout must be above 0, at most 60 s");
    }
    return c;
  }

  void publish(
    std::size_t axis, const AxisReading & reading, const builtin_interfaces::msg::Time & stamp)
  {
    OdriveStatus out;
    out.header.stamp = stamp;
    out.axis = devices_[axis];
    out.axis_error = reading.status.error;
    out.axis_state = reading.status.state;
    out.procedure_result = reading.status.result;
    out.ready = reading.ready;
    out.heartbeat_lost = reading.heartbeat_lost;
    status_->publish(out);
  }

  void tick()
  {
    for (std::size_t i = 0; i < kAxes; ++i) {
      if (active_[i]) {
        if (const auto reading = readiness_->check(i, codec::steady_seconds())) {
          publish(i, *reading, now());
        }
      }
    }
  }

  void on_frame(std::size_t axis, const CanFrame & msg)
  {
    if (msg.type != heartbeat_type_) {
      return;
    }
    const auto reading = readiness_->heartbeat(
      axis, codec::frame_data(msg), msg.length, codec::steady_seconds());
    auto & counts = diagnostics_->board(axis);
    ++(reading ? counts.decoded : counts.ignored);
    if (reading) {
      publish(axis, *reading, msg.header.stamp);
    }
  }

  std::unique_ptr<codec::DecoderDiagnostics> diagnostics_;
  std::unique_ptr<OdriveReadiness> readiness_;
  std::array<bool, kAxes> active_{};
  std::vector<std::string> devices_;
  uint8_t heartbeat_type_ = 1;
  std::array<rclcpp::Subscription<CanFrame>::SharedPtr, kAxes> rx_;
  rclcpp::Publisher<OdriveStatus>::SharedPtr status_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rover_sensors

RCLCPP_COMPONENTS_REGISTER_NODE(rover_sensors::OdriveSensorNode)
