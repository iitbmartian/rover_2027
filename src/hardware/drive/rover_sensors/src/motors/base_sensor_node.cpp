// The link base board's readings: its frames to base_readings and its limit switches to ls_base.
#include <cstdint>
#include <optional>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_msgs/msg/base_readings.hpp"
#include "rover_sensors/motors/board_reader.hpp"
#include "rover_sensors/motors/limit_switches.hpp"
#include "std_msgs/msg/int8_multi_array.hpp"

namespace rover_sensors
{

using rover_msgs::msg::BaseReadings;
using rover_msgs::msg::CanFrame;
using std_msgs::msg::Int8MultiArray;

class BaseSensorNode : public rclcpp::Node
{
public:
  explicit BaseSensorNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("base_sensor", options), board_(*this)
  {
    feedback_ = codec::message_param(
      *this, "feedback", 2, 6, {{"quad_1", 0, "uint16"}, {"quad_2", 2, "uint16"},
        {"current", 4, "uint16"}});
    limit_ = codec::message_param(
      *this, "limit", 10, 2, {{"left", 0, "uint8"}, {"right", 1, "uint8"}});
    switch_wiring_ = limit_switches_param(*this);

    readings_ = create_publisher<BaseReadings>(
      declare_parameter<std::string>("readings_topic", "base_readings"),
      codec::depth_param(*this, "state_depth", 100));
    switches_ = create_publisher<Int8MultiArray>(
      declare_parameter<std::string>("limit_switch_topic", "ls_base"),
      codec::depth_param(*this, "limit_depth", 100));
    board_.start(
      {feedback_.type, limit_.type}, [this](const CanFrame & msg) {return on_frame(msg);});
  }

private:
  std::optional<bool> on_frame(const CanFrame & msg)
  {
    if (msg.type == feedback_.type) {
      const auto values = codec::reading(feedback_, codec::frame_data(msg), msg.length, UINT16_MAX);
      if (!values) {
        return false;
      }
      BaseReadings out;
      out.header.stamp = msg.header.stamp;
      out.quad_1 = (*values)[0];
      out.quad_2 = (*values)[1];
      out.current = (*values)[2];
      readings_->publish(out);
      return true;
    }
    if (msg.type == limit_.type) {
      const auto values = codec::read(limit_, codec::frame_data(msg), msg.length);
      if (!values) {
        return false;
      }
      switches_->publish(switch_wiring_.read((*values)[0], (*values)[1]));
      return true;
    }
    return std::nullopt;
  }

  BoardReader board_;
  codec::Message feedback_, limit_;
  LimitSwitches switch_wiring_;
  rclcpp::Publisher<BaseReadings>::SharedPtr readings_;
  rclcpp::Publisher<Int8MultiArray>::SharedPtr switches_;
};

}  // namespace rover_sensors

RCLCPP_COMPONENTS_REGISTER_NODE(rover_sensors::BaseSensorNode)
