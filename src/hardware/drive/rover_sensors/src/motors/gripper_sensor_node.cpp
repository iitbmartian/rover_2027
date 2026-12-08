// The gripper, the reading side: its readings frames to gripper_readings, and in diagnostics whether
// it is streaming.
#include <memory>
#include <optional>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_can/codec/board_params.hpp"
#include "rover_can/codec/stream.hpp"
#include "rover_msgs/msg/gripper_readings.hpp"
#include "rover_sensors/motors/board_reader.hpp"

namespace rover_sensors
{

using rover_msgs::msg::CanFrame;
using rover_msgs::msg::GripperReadings;

class GripperSensorNode : public rclcpp::Node
{
public:
  explicit GripperSensorNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("gripper_sensor", options), reader_(*this)
  {
    feedback_ = codec::message_param(
      *this, "feedback", 2, 5, {{"quad_1", 0, "uint8"}, {"quad_2", 1, "uint8"},
        {"acs_1", 2, "uint8"}, {"acs_2", 3, "uint8"}, {"status", 4, "uint8"}});
    stream_ = codec::Stream(codec::seconds_param(*this, "start.readings_timeout", 0.5));
    readings_ = create_publisher<GripperReadings>(
      declare_parameter<std::string>("readings_topic", "gripper_readings"),
      codec::depth_param(*this, "state_depth", 100));
    reader_.status(
      [this](diagnostic_msgs::msg::DiagnosticStatus & status) {
        const bool running = stream_.running(codec::steady_seconds());
        codec::add_value(status, "streaming", running ? "true" : "false");
        if (!running) {
          status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
          status.message = "not streaming: no readings";
        }
      });
    reader_.start({feedback_.type}, [this](const CanFrame & msg) {return on_frame(msg);});
  }

private:
  std::optional<bool> on_frame(const CanFrame & msg)
  {
    if (msg.type != feedback_.type) {
      return std::nullopt;
    }
    const auto values = codec::reading(feedback_, codec::frame_data(msg), msg.length, UINT8_MAX);
    if (!values) {
      return false;
    }
    stream_.reading(codec::steady_seconds());
    GripperReadings out;
    out.header.stamp = msg.header.stamp;
    out.quad_1 = (*values)[0];
    out.quad_2 = (*values)[1];
    out.current_1 = (*values)[2];
    out.current_2 = (*values)[3];
    out.status = (*values)[4];
    readings_->publish(out);
    return true;
  }

  BoardReader reader_;
  codec::Message feedback_;
  codec::Stream stream_;
  rclcpp::Publisher<GripperReadings>::SharedPtr readings_;
};

}  // namespace rover_sensors

RCLCPP_COMPONENTS_REGISTER_NODE(rover_sensors::GripperSensorNode)
