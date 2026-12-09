// The wrist board's readings: its frames to wrist_readings.
#include <cstdint>
#include <optional>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_msgs/msg/wrist_readings.hpp"
#include "rover_sensors/shared/board_reader.hpp"

namespace rover_sensors
{

using rover_msgs::msg::CanFrame;
using rover_msgs::msg::WristReadings;

class WristSensorNode : public rclcpp::Node
{
public:
  explicit WristSensorNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("wrist_sensor", options), board_(*this)
  {
    feedback_ = codec::message_param(
      *this, "feedback", 2, 8, {{"quad_1", 0, "uint16"}, {"quad_2", 2, "uint16"},
        {"acs_1", 4, "uint16"}, {"acs_2", 6, "uint16"}});
    readings_ = create_publisher<WristReadings>(
      declare_parameter<std::string>("readings_topic", "wrist_readings"),
      codec::depth_param(*this, "state_depth", 100));
    board_.start({feedback_.type}, [this](const CanFrame & msg) {return on_frame(msg);});
  }

private:
  std::optional<bool> on_frame(const CanFrame & msg)
  {
    if (msg.type != feedback_.type) {
      return std::nullopt;
    }
    const auto values = codec::reading(feedback_, codec::frame_data(msg), msg.length, UINT16_MAX);
    if (!values) {
      return false;
    }
    WristReadings out;
    out.header.stamp = msg.header.stamp;
    out.quad_1 = (*values)[0];
    out.quad_2 = (*values)[1];
    out.current_1 = (*values)[2];
    out.current_2 = (*values)[3];
    readings_->publish(out);
    return true;
  }

  BoardReader board_;
  codec::Message feedback_;
  rclcpp::Publisher<WristReadings>::SharedPtr readings_;
};

}  // namespace rover_sensors

RCLCPP_COMPONENTS_REGISTER_NODE(rover_sensors::WristSensorNode)
