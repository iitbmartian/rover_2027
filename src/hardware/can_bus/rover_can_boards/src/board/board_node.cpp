#include "rover_can_boards/board/board_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rover_can_boards/odrive/odrive_fields.hpp"
#include "rover_can_boards/stm32/stm32_fields.hpp"
#include "rover_can_bus/codec/codec.hpp"
#include "rover_can_bus/common/clock_time.hpp"

namespace rover_can_boards
{

using rover_msgs::msg::BoardHeartbeat;
using rover_msgs::msg::CanFrame;

namespace codec = rover_can_bus::codec;

template<typename Fields>
BoardNode<Fields>::BoardNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("board_node", options),  // the launch gives the real name
  parameters_(*this),
  settings_(parameters_.settings()),
  check_(settings_.rules),
  source_(static_cast<int>(settings_.value_max), std::random_device{}()),
  decoder_(settings_.rx_frames),
  encoder_(settings_.tx_frames),
  safe_(settings_.tx_frames),
  state_(Fields::blank_state())
{
  check_names();
  const auto reliable = [](int64_t depth) {
      return rclcpp::QoS(rclcpp::KeepLast(static_cast<std::size_t>(depth))).reliable();
    };
  rx_ = create_subscription<CanFrame>(
    settings_.rx_topic, reliable(settings_.rx_depth),
    [this](CanFrame::ConstSharedPtr frame) {on_frame(*frame);});
  tx_ = create_publisher<CanFrame>(settings_.tx_topic, reliable(settings_.tx_depth));
  state_pub_ = create_publisher<State>(settings_.state_topic, reliable(settings_.state_depth));
  if (settings_.accept_commands) {
    command_ = create_subscription<Command>(
      settings_.command_topic, reliable(settings_.command_depth),
      [this](typename Command::ConstSharedPtr command) {on_command(*command);});
  }
  // a live and a latched subscription: a latched one alone never hears a publisher that is not
  // latched, and a live one alone misses what was sent before the start
  const auto heard = [this](std_msgs::msg::Bool::ConstSharedPtr brake) {on_brake(brake->data);};
  brake_live_ = create_subscription<std_msgs::msg::Bool>(
    settings_.brake_topic, reliable(10), heard);
  rclcpp::SubscriptionOptions quiet;
  quiet.event_callbacks.incompatible_qos_callback =
    [](rclcpp::QOSRequestedIncompatibleQoSInfo &) {};
  brake_latched_ = create_subscription<std_msgs::msg::Bool>(
    settings_.brake_topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(), heard,
    quiet);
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
  for (const auto & [side, rules] :
    {std::make_pair("rx", &settings_.rx_frames), std::make_pair("tx", &settings_.tx_frames)})
  {
    for (const FrameRule & rule : *rules) {
      for (const FieldRule & field : rule.fields) {
        units_.emplace_back(std::string(side) + "." + rule.name + "." + field.name, field.unit);
      }
    }
  }
  publish_health(true);
  RCLCPP_INFO(
    get_logger(), "board %s (%s) ready, commands %s", settings_.board.c_str(), Fields::kKind,
    settings_.accept_commands ? "accepted" : "not accepted");
}

template<typename Fields>
void BoardNode<Fields>::check_names() const
{
  const auto & states = Fields::state_names();
  const auto & commands = Fields::command_names();
  const auto known = [](const std::vector<std::string> & names, const std::string & name) {
      return std::find(names.begin(), names.end(), name) != names.end();
    };
  for (const FrameRule & rule : settings_.rx_frames) {
    for (const FieldRule & field : rule.fields) {
      if (!known(states, field.name)) {
        throw std::invalid_argument(
                "rx." + rule.name + ".fields: " + field.name + " is no state field");
      }
    }
  }
  for (const FrameRule & rule : settings_.tx_frames) {
    for (const FieldRule & field : rule.fields) {
      if (!field.counter && !field.constant && !known(commands, field.name)) {
        throw std::invalid_argument(
                "tx." + rule.name + ".fields: " + field.name + " is no command field");
      }
    }
    for (const std::string & name : rule.unless) {
      if (!known(commands, name)) {
        throw std::invalid_argument("tx." + rule.name + ".unless: " + name +
            " is no command field");
      }
    }
    if (!rule.send_when.empty() && !known(commands, rule.send_when)) {
      throw std::invalid_argument(
              "tx." + rule.name + ".send_when: " + rule.send_when + " is no command field");
    }
  }
}

template<typename Fields>
void BoardNode<Fields>::on_frame(const CanFrame & frame)
{
  if (frame.node_id != settings_.node_id) {
    return;
  }
  ++counts_.frames_seen;
  if (frame.type == settings_.reply.type) {
    on_reply(frame);
  }
  on_data(frame);
}

template<typename Fields>
void BoardNode<Fields>::on_data(const CanFrame & frame)
{
  const Decoding found = decoder_.take(frame.type, frame.data, frame.length);
  if (!found.listed) {
    return;
  }
  if (!found.refusal.empty()) {
    ++counts_.frames_refused;
    counts_.last_refusal = found.refusal;
    return;
  }
  for (const DecodedValue & value : found.values) {
    Fields::set_state(state_, value.name, value.value, frame.header.stamp);
  }
  Fields::label(state_, settings_.board, found.frame, frame.header.stamp);
  state_pub_->publish(state_);
  ++counts_.frames_decoded;
}

template<typename Fields>
void BoardNode<Fields>::on_command(const Command & command)
{
  if (brake_) {
    send_safe_frames();
    return;
  }
  const Encoding found = encoder_.encode(
    [&command](const std::string & name) {return Fields::command_value(command, name);});
  if (!found.refusal.empty()) {
    ++counts_.commands_refused;
    counts_.last_refusal = found.refusal;
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "command refused: %s", found.refusal.c_str());
    return;
  }
  for (const EncodedFrame & frame : found.frames) {
    send(frame);
    safe_.sent(frame.name);
  }
  if (!found.frames.empty()) {
    ++counts_.commands_sent;
  }
}

template<typename Fields>
void BoardNode<Fields>::on_brake(bool engaged)
{
  const bool engaging = engaged && !brake_;
  brake_ = engaged;
  if (engaging) {
    send_safe_frames();
  }
}

template<typename Fields>
void BoardNode<Fields>::send_safe_frames()
{
  for (const EncodedFrame & frame : safe_.due()) {
    send(frame);
    ++counts_.brake_frames_sent;
  }
}

template<typename Fields>
void BoardNode<Fields>::send(const EncodedFrame & frame)
{
  CanFrame message;
  message.header.stamp = now();
  message.node_id = static_cast<uint8_t>(settings_.node_id);
  message.type = frame.type;
  message.length = frame.length;
  std::copy(frame.data.begin(), frame.data.end(), message.data.begin());
  tx_->publish(message);
}

template<typename Fields>
void BoardNode<Fields>::on_reply(const CanFrame & frame)
{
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

template<typename Fields>
void BoardNode<Fields>::on_heartbeat()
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

template<typename Fields>
void BoardNode<Fields>::on_report()
{
  publish_health(true);
}

template<typename Fields>
void BoardNode<Fields>::on_diagnostics()
{
  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = now();
  array.status.push_back(
    BoardDiagnostics::status(
      get_name(), settings_.board, Fields::kKind, counts_,
      check_.report(rover_can_bus::steady_now()),
      units_));
  diagnostics_->publish(array);
}

template<typename Fields>
void BoardNode<Fields>::publish_health(bool always)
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

template<typename Fields>
BoardHeartbeat BoardNode<Fields>::health_message(const HeartbeatReport & report) const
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

template class BoardNode<Stm32Fields>;
template class BoardNode<OdriveFields>;

}  // namespace rover_can_boards
