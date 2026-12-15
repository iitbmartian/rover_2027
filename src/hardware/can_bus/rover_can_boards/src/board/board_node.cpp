#include "rover_can_boards/board/board_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <string>

#include "rover_can_bus/codec/codec.hpp"
#include "rover_can_bus/common/clock_time.hpp"

namespace rover_can_boards
{

using rover_msgs::msg::BoardHeartbeat;
using rover_msgs::msg::CanFrame;

namespace codec = rover_can_bus::codec;

BoardNode::BoardNode(const std::string & kind, const rclcpp::NodeOptions & options)
: rclcpp::Node("board_node", options),  // the launch gives the real name
  kind_(kind),
  parameters_(*this),
  settings_(parameters_.settings()),
  check_(settings_.rules),
  source_(static_cast<int>(settings_.value_max), std::random_device{}())
{
  const auto reliable = [](int64_t depth) {
      return rclcpp::QoS(rclcpp::KeepLast(static_cast<std::size_t>(depth))).reliable();
    };
  rx_ = create_subscription<CanFrame>(
    settings_.rx_topic, reliable(settings_.rx_depth),
    [this](CanFrame::ConstSharedPtr frame) {on_frame(*frame);});
  tx_ = create_publisher<CanFrame>(settings_.tx_topic, reliable(settings_.tx_depth));
  health_ = create_publisher<BoardHeartbeat>(
    settings_.health_topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
  diagnostics_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    settings_.diagnostics_topic, reliable(10));

  if (settings_.rules.answers) {
    heartbeat_timer_ = create_wall_timer(
      rover_can_bus::period(settings_.period), [this]() {on_heartbeat();});
  }
  report_timer_ = create_wall_timer(
    rover_can_bus::period(settings_.health_period), [this]() {on_report();});
  diagnostics_timer_ = create_wall_timer(
    rover_can_bus::period(1.0 / settings_.diagnostics_rate), [this]() {on_diagnostics();});
  publish_health(true);
  RCLCPP_INFO(get_logger(), "board %s (%s) ready", settings_.board.c_str(), kind_.c_str());
}

void BoardNode::on_frame(const CanFrame & frame)
{
  if (frame.node_id != settings_.node_id) {
    return;
  }
  ++counts_.frames_seen;
  if (frame.type != settings_.reply.type) {
    return;
  }
  ++counts_.replies_seen;
  HeartbeatReply reply;
  reply.length_ok = frame.length >= settings_.reply.length;
  if (reply.length_ok) {
    for (const NamedField & item : settings_.reply.fields) {
      const auto value = codec::decode(frame.data, frame.length, item.field);
      if (!value) {
        reply.length_ok = false;
        break;
      }
      reply.fields[item.name] = static_cast<int64_t>(std::llround(*value));
    }
  }
  check_.reply(reply, rover_can_bus::steady_now());
  publish_health(true);
}

void BoardNode::on_heartbeat()
{
  source_.next();
  const auto [first, second] = source_.numbers();
  codec::Data data{};
  const auto & numbers = settings_.request.fields;
  if (!codec::encode(data, numbers[0].field, first) ||
    !codec::encode(data, numbers[1].field, second))
  {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 5000, "heartbeat request: the numbers do not fit the frame");
    return;
  }
  CanFrame frame;
  frame.header.stamp = now();
  frame.node_id = static_cast<uint8_t>(settings_.node_id);
  frame.type = settings_.request.type;
  frame.length = static_cast<uint8_t>(settings_.request.length);
  std::copy(data.begin(), data.end(), frame.data.begin());
  tx_->publish(frame);
  ++counts_.requests_sent;
  check_.request_sent(static_cast<int64_t>(first + second), rover_can_bus::steady_now());
  publish_health(false);
}

void BoardNode::on_report()
{
  publish_health(true);
}

void BoardNode::on_diagnostics()
{
  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = now();
  array.status.push_back(
    BoardDiagnostics::status(
      get_name(), settings_.board, kind_, counts_, check_.report(rover_can_bus::steady_now())));
  diagnostics_->publish(array);
}

void BoardNode::publish_health(bool always)
{
  const HeartbeatReport report = check_.report(rover_can_bus::steady_now());
  const bool changed =
    !published_any_ || report.ready != published_ready_ || report.reason != published_reason_;
  if (!always && !changed) {
    return;
  }
  published_any_ = true;
  published_ready_ = report.ready;
  published_reason_ = report.reason;
  health_->publish(health_message(report));
}

BoardHeartbeat BoardNode::health_message(const HeartbeatReport & report) const
{
  BoardHeartbeat message;
  message.header.stamp = now();
  message.board = settings_.board;
  message.ready = report.ready;
  message.reason = report.reason;
  message.heartbeat_delay = report.delay;
  message.last_age = report.last_age;
  message.wrong_replies = report.wrong_replies;
  message.restarted = static_cast<int8_t>(report.restarted);
  message.protocol_version = static_cast<int32_t>(report.protocol_version);
  message.config_hash = report.config_hash;
  message.flags = report.flags;
  return message;
}

}  // namespace rover_can_boards
