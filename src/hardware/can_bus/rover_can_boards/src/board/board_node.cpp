#include "rover_can_boards/board/board_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rover_can_boards/board/board_parameter_table.hpp"
#include "rover_can_boards/debug/board_dump.hpp"
#include "rover_can_boards/odrive/odrive_fields.hpp"
#include "rover_can_boards/stm32/stm32_fields.hpp"
#include "rover_can_bus/codec/codec.hpp"
#include "rover_can_bus/common/clock_time.hpp"
#include "rover_can_bus/parameters/parameter_checks.hpp"

namespace rover_can_boards
{

using rover_msgs::msg::BoardHeartbeat;
using rover_msgs::msg::CanFrame;

namespace codec = rover_can_bus::codec;

namespace
{

int64_t steady_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string number(double value)
{
  char text[32];
  std::snprintf(text, sizeof(text), "%g", value);
  return text;
}

std::string frame_names(const std::vector<FrameRule> & rules)
{
  std::string out;
  for (const FrameRule & rule : rules) {
    out += (out.empty() ? "" : ", ") + rule.name + " (type " + std::to_string(rule.type) + ")";
  }
  return out.empty() ? "none" : out;
}

}  // namespace

template<typename Fields>
BoardNode<Fields>::BoardNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("board_node", options),  // the launch gives the real name
  parameters_(*this),
  settings_(parameters_.settings()),
  rx_log_(get_logger().get_child("rx")),
  tx_log_(get_logger().get_child("tx")),
  heartbeat_log_(get_logger().get_child("heartbeat")),
  brake_log_(get_logger().get_child("brake")),
  command_log_(get_logger().get_child("command")),
  trace_(settings_.board),
  events_(static_cast<std::size_t>(settings_.event_log_size)),
  check_(settings_.rules),
  source_(static_cast<int>(settings_.value_max), std::random_device{}()),
  decoder_(settings_.rx_frames),
  encoder_(settings_.tx_frames),
  safe_(settings_.tx_frames),
  state_(Fields::blank_state())
{
  check_names(settings_);
  trace_.set(settings_.trace_direction, settings_.trace_throttle);
  create_parts();
  live_ = std::make_unique<rover_can_bus::LiveParameters>(
    get_node_parameters_interface(), get_node_base_interface(), get_node_timers_interface(),
    BoardParameterTable::build(parameters_.names()), settings_.restart_delay,
    [this](const std::string & name, const rclcpp::ParameterValue & value) {
      apply_live(name, value);
    },
    [this]() {restart();});
  publish_health(true);
  RCLCPP_INFO(
    get_logger(), "board %s (%s) ready, commands %s", settings_.board.c_str(), Fields::kKind,
    settings_.accept_commands ? "accepted" : "not accepted");
}

template<typename Fields>
void BoardNode<Fields>::create_parts()
{
  rx_.reset();
  command_.reset();
  bench_command_.reset();
  bench_release_.reset();
  bench_watch_timer_.reset();
  brake_live_.reset();
  brake_latched_.reset();
  tx_.reset();
  state_pub_.reset();
  health_.reset();
  diagnostics_.reset();
  dump_.reset();
  heartbeat_timer_.reset();
  report_timer_.reset();
  diagnostics_timer_.reset();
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
    bench_command_ = create_subscription<Command>(
      settings_.bench_command_topic, reliable(settings_.command_depth),
      [this](typename Command::ConstSharedPtr command) {on_bench_command(*command);});
    bench_release_ = create_subscription<std_msgs::msg::Empty>(
      settings_.bench_release_topic, reliable(10),
      [this](std_msgs::msg::Empty::ConstSharedPtr) {on_bench_release();});
    start_timer(bench_watch_timer_, 1.0, [this]() {on_bench_watch();});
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
    start_timer(heartbeat_timer_, settings_.period, [this]() {on_heartbeat();});
  }
  start_timer(report_timer_, settings_.health_period, [this]() {on_report();});
  start_timer(
    diagnostics_timer_, 1.0 / settings_.diagnostics_rate, [this]() {on_diagnostics();});
  units_.clear();
  for (const auto & [side, rules] :
    {std::make_pair("rx", &settings_.rx_frames), std::make_pair("tx", &settings_.tx_frames)})
  {
    for (const FrameRule & rule : *rules) {
      for (const FieldRule & field : rule.fields) {
        units_.emplace_back(std::string(side) + "." + rule.name + "." + field.name, field.unit);
      }
    }
  }
  dump_ = create_service<std_srvs::srv::Trigger>(
    settings_.dump_service,
    [this](
      const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
      response->success = true;
      response->message = dump_text();
    });
}

template<typename Fields>
void BoardNode<Fields>::start_timer(
  rclcpp::TimerBase::SharedPtr & timer, double seconds, std::function<void()> callback)
{
  if (timer) {
    timer->cancel();
  }
  timer = create_wall_timer(rover_can_bus::period(seconds), std::move(callback));
}

template<typename Fields>
void BoardNode<Fields>::check_names(const BoardSettings & settings)
{
  const auto & states = Fields::state_names();
  const auto & commands = Fields::command_names();
  const auto known = [](const std::vector<std::string> & names, const std::string & name) {
      return std::find(names.begin(), names.end(), name) != names.end();
    };
  for (const FrameRule & rule : settings.rx_frames) {
    for (const FieldRule & field : rule.fields) {
      if (!known(states, field.name)) {
        throw std::invalid_argument(
                "rx." + rule.name + ".fields: " + field.name + " is no state field");
      }
    }
  }
  for (const FrameRule & rule : settings.tx_frames) {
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
  trace_rx(frame);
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
    counts_.last_rx_refusal = found.refusal;
    events_.refusal("rx", found.refusal, steady_ns());
    RCLCPP_WARN_THROTTLE(rx_log_, *get_clock(), 5000, "frame refused: %s", found.refusal.c_str());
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
  if (priority_.from_mobility() == CommandPriority::Verdict::kDrop) {
    ++counts_.mobility_dropped;
    RCLCPP_DEBUG(command_log_, "command dropped, the Bench holds the board");
    return;
  }
  if (brake_) {
    RCLCPP_DEBUG(command_log_, "command answered with the safe frames, the brake is engaged");
    send_safe_frames(counts_.brake_frames_sent);
    return;
  }
  pass(command);
}

template<typename Fields>
void BoardNode<Fields>::on_bench_command(const Command & command)
{
  const bool held = priority_.source() == CommandSource::kBench;
  const CommandPriority::Verdict verdict = priority_.from_bench(Fields::is_zero(command));
  if (verdict == CommandPriority::Verdict::kRefuse) {
    const std::string why = "the brake ended the Bench run: the Bench waits for a zero command";
    ++counts_.commands_refused;
    counts_.last_tx_refusal = why;
    events_.refusal("tx", why, steady_ns());
    RCLCPP_WARN_THROTTLE(command_log_, *get_clock(), 5000, "Bench command refused: %s", why.c_str());
    send_safe_frames(counts_.brake_frames_sent);
    return;
  }
  if (!held) {
    RCLCPP_INFO(command_log_, "the Bench holds the board, mobility's commands are dropped");
  }
  ++counts_.bench_commands;
  pass(command);  // the brake does not hold the Bench back
}

template<typename Fields>
void BoardNode<Fields>::on_bench_release()
{
  hand_back("the Bench released the board");
}

template<typename Fields>
void BoardNode<Fields>::on_bench_watch()
{
  if (priority_.bench_involved() && bench_command_ && bench_command_->get_publisher_count() == 0) {
    hand_back("the Bench went away");
  }
}

template<typename Fields>
void BoardNode<Fields>::hand_back(const char * why)
{
  const bool ran = priority_.source() == CommandSource::kBench;
  if (!priority_.release()) {
    return;
  }
  if (ran) {
    send_safe_frames(counts_.stop_frames_sent);
  }
  RCLCPP_INFO(command_log_, "%s, the board follows mobility again", why);
}

template<typename Fields>
void BoardNode<Fields>::pass(const Command & command)
{
  if (waiting_for_zero_) {
    if (!Fields::is_zero(command)) {
      const std::string why = "waiting for a zero command after a restart";
      ++counts_.commands_refused;
      counts_.last_tx_refusal = why;
      events_.refusal("tx", why, steady_ns());
      RCLCPP_WARN_THROTTLE(
        command_log_, *get_clock(), 5000, "command refused: %s", why.c_str());
      send_safe_frames(counts_.stop_frames_sent);
      return;
    }
    waiting_for_zero_ = false;
    events_.commands_resumed(steady_ns());
    RCLCPP_INFO(command_log_, "zero command received, commands pass again");
  }
  const Encoding found = encoder_.encode(
    [&command](const std::string & name) {return Fields::command_value(command, name);});
  if (!found.refusal.empty()) {
    ++counts_.commands_refused;
    counts_.last_tx_refusal = found.refusal;
    events_.refusal("tx", found.refusal, steady_ns());
    RCLCPP_WARN_THROTTLE(
      command_log_, *get_clock(), 5000, "command refused: %s", found.refusal.c_str());
    return;
  }
  for (const EncodedFrame & frame : found.frames) {
    send(frame, &command);
    safe_.sent(frame.name);
  }
  if (!found.frames.empty()) {
    ++counts_.commands_sent;
    RCLCPP_DEBUG(command_log_, "command sent as %zu frame(s)", found.frames.size());
  }
}

template<typename Fields>
void BoardNode<Fields>::on_brake(bool engaged)
{
  const bool engaging = engaged && !brake_;
  brake_ = engaged;
  events_.brake(engaged, steady_ns());
  RCLCPP_DEBUG(brake_log_, "brake %s", engaged ? "engaged" : "released");
  if (engaging && priority_.brake_engaged()) {
    RCLCPP_INFO(
      brake_log_, "brake engaged: the Bench run stopped, the Bench waits for a zero command");
  }
  if (engaging) {
    send_safe_frames(counts_.brake_frames_sent);
  }
}

template<typename Fields>
void BoardNode<Fields>::send_safe_frames(uint64_t & counted)
{
  for (const EncodedFrame & frame : safe_.due()) {
    send(frame, nullptr);
    ++counted;
  }
}

template<typename Fields>
void BoardNode<Fields>::send(const EncodedFrame & frame, const Command * command)
{
  trace_tx(frame.name, frame.type, frame.length, frame.data, command);
  ++counts_.frames_sent;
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
  RCLCPP_DEBUG(heartbeat_log_, "reply %zu field(s), length %u", reply.fields.size(),
    static_cast<unsigned>(frame.length));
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
      heartbeat_log_, *get_clock(), 5000, "heartbeat request: the numbers do not fit the frame");
    return;
  }
  CanFrame frame;
  frame.header.stamp = now();
  frame.node_id = static_cast<uint8_t>(settings_.node_id);
  frame.type = settings_.request.type;
  frame.length = static_cast<uint8_t>(settings_.request.length);
  std::copy(data.begin(), data.end(), frame.data.begin());
  trace_tx(settings_.request.name, frame.type, frame.length, data, nullptr);
  tx_->publish(frame);
  ++counts_.frames_sent;
  ++counts_.requests_sent;
  RCLCPP_DEBUG(heartbeat_log_, "request %.0f + %.0f", first, second);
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
      check_.report(rover_can_bus::steady_now()), brake_, waiting_for_zero_, units_));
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
  events_.heartbeat(report.ready, report.reason, steady_ns());
  if (changed) {
    const std::string verdict = report.ready ? "ready" : "not ready: " + report.reason;
    RCLCPP_INFO(heartbeat_log_, "%s", verdict.c_str());
  }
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

template<typename Fields>
void BoardNode<Fields>::apply_live(const std::string & name, const rclcpp::ParameterValue & value)
{
  if (name == "event_log_size") {
    settings_.event_log_size = value.get<int64_t>();
    events_.set_capacity(static_cast<std::size_t>(settings_.event_log_size));
  } else if (name == "trace.direction") {
    settings_.trace_direction = value.get<std::string>();
    trace_.set(settings_.trace_direction, trace_.throttle());
  } else if (name == "trace.throttle") {
    settings_.trace_throttle = value.get<double>();
    trace_.set(trace_.direction(), settings_.trace_throttle);
  } else if (name == "diagnostics_rate") {
    settings_.diagnostics_rate = value.get<double>();
    start_timer(
      diagnostics_timer_, 1.0 / settings_.diagnostics_rate, [this]() {on_diagnostics();});
  } else if (name == "health_period") {
    settings_.health_period = value.get<double>();
    start_timer(report_timer_, settings_.health_period, [this]() {on_report();});
  } else if (name == "heartbeat.period") {
    settings_.period = value.get<double>();
    if (settings_.rules.answers) {
      start_timer(heartbeat_timer_, settings_.period, [this]() {on_heartbeat();});
    }
  } else if (name == "heartbeat.timeout") {
    settings_.rules.timeout = value.get<double>();
    check_.set_timeout(settings_.rules.timeout);
  } else if (name == "restart_delay") {
    settings_.restart_delay = value.get<double>();
    live_->set_restart_delay(settings_.restart_delay);
  }
  RCLCPP_INFO(get_logger(), "parameter %s is now set", name.c_str());
}

template<typename Fields>
void BoardNode<Fields>::restart()
{
  RCLCPP_INFO(get_logger(), "restart: parameters changed, sending the stop and rebuilding");
  send_safe_frames(counts_.stop_frames_sent);
  waiting_for_zero_ = true;
  ++counts_.restarts;
  try {
    const BoardParameters fresh(*this);
    check_names(fresh.settings());
    HeartbeatCheck check(fresh.settings().rules);
    auto entries = BoardParameterTable::build(fresh.names());
    settings_ = fresh.settings();
    check_ = std::move(check);
    decoder_ = FrameDecoder(settings_.rx_frames);
    encoder_ = FrameEncoder(settings_.tx_frames);
    // the frames that were stopped stay due, so a refused command is answered with their stop
    const std::vector<EncodedFrame> stopped = safe_.due();
    safe_ = SafeFrames(settings_.tx_frames);
    for (const EncodedFrame & frame : stopped) {
      safe_.sent(frame.name);
    }
    source_ = HeartbeatSource(static_cast<int>(settings_.value_max), std::random_device{}());
    trace_ = BoardTrace(settings_.board);
    trace_.set(settings_.trace_direction, settings_.trace_throttle);
    events_.set_capacity(static_cast<std::size_t>(settings_.event_log_size));
    live_->set_entries(std::move(entries));
    live_->set_restart_delay(settings_.restart_delay);
    create_parts();
    published_any_ = false;
    publish_health(true);
    events_.restarted("stopped, rebuilt, waiting for a zero command", steady_ns());
    RCLCPP_INFO(
      get_logger(), "restart: board %s rebuilt, commands wait for a zero command",
      settings_.board.c_str());
  } catch (const std::exception & error) {
    events_.restarted(
      std::string("failed, the old parts keep running: ") + error.what(), steady_ns());
    RCLCPP_ERROR(
      get_logger(), "restart failed, the old parts keep running, commands wait for a zero: %s",
      error.what());
  }
}

template<typename Fields>
std::string BoardNode<Fields>::unit_of(
  const std::vector<FrameRule> & rules, const std::string & frame, const std::string & field) const
{
  for (const FrameRule & rule : rules) {
    if (rule.name != frame) {
      continue;
    }
    for (const FieldRule & item : rule.fields) {
      if (item.name == field || item.name + "_range" == field) {
        return item.unit;
      }
    }
  }
  return "";
}

template<typename Fields>
void BoardNode<Fields>::trace_rx(const CanFrame & frame)
{
  if (!trace_.due(TraceSide::kRx, steady_ns())) {
    return;
  }
  TracedFrame traced;
  traced.name = "unlisted";
  traced.type = frame.type;
  traced.length = frame.length;
  traced.data = frame.data;
  if (frame.type == settings_.reply.type) {
    traced.name = settings_.reply.name;
    for (const NamedField & item : settings_.reply.fields) {
      const auto value = codec::decode(frame.data, frame.length, item.field);
      if (value) {
        traced.values.push_back({item.name, *value, ""});
      }
    }
  } else {
    const Decoding found = decoder_.take(frame.type, frame.data, frame.length);
    if (found.listed) {
      traced.name = found.frame;
      for (const DecodedValue & value : found.values) {
        traced.values.push_back(
          {value.name, value.value, unit_of(settings_.rx_frames, found.frame, value.name)});
      }
    }
  }
  RCLCPP_INFO(rx_log_, "%s", trace_.line(TraceSide::kRx, traced).c_str());
}

template<typename Fields>
void BoardNode<Fields>::trace_tx(
  const std::string & name, uint8_t type, uint8_t length, const codec::Data & data,
  const Command * command)
{
  if (!trace_.due(TraceSide::kTx, steady_ns())) {
    return;
  }
  TracedFrame traced;
  traced.name = name;
  traced.type = type;
  traced.length = length;
  traced.data = data;
  if (command != nullptr) {
    for (const FrameRule & rule : settings_.tx_frames) {
      if (rule.name != name) {
        continue;
      }
      for (const FieldRule & field : rule.fields) {
        const auto value = Fields::command_value(*command, field.name);
        if (value) {
          traced.values.push_back({field.name, *value, field.unit});
        }
      }
    }
  }
  RCLCPP_INFO(tx_log_, "%s", trace_.line(TraceSide::kTx, traced).c_str());
}

template<typename Fields>
std::string BoardNode<Fields>::dump_text() const
{
  const std::string reply =
    settings_.reply.name + " (type " + std::to_string(settings_.reply.type) + ")";
  const std::string request = !settings_.rules.answers ? "none, the board sends it unasked" :
    settings_.request.name + " (type " + std::to_string(settings_.request.type) + ") every " +
    number(settings_.period) + " s";
  DumpInput input;
  input.node = get_name();
  input.board = settings_.board;
  input.kind = Fields::kKind;
  input.settings = {
    {"node_id", std::to_string(settings_.node_id)},
    {"accept_commands", settings_.accept_commands ? "yes" : "no"},
    {"rx_topic", settings_.rx_topic},
    {"tx_topic", settings_.tx_topic},
    {"state_topic", settings_.state_topic},
    {"command_topic", settings_.command_topic},
    {"bench_command_topic", settings_.bench_command_topic},
    {"bench_release_topic", settings_.bench_release_topic},
    {"command_source", CommandPriority::name(priority_.source())},
    {"bench_commands", std::to_string(counts_.bench_commands)},
    {"mobility_dropped", std::to_string(counts_.mobility_dropped)},
    {"health_topic", settings_.health_topic},
    {"brake_topic", settings_.brake_topic},
    {"dump_service", settings_.dump_service},
    {"heartbeat.reply", reply},
    {"heartbeat.request", request},
    {"heartbeat.timeout", number(settings_.rules.timeout) + " s"},
    {"rx_frames", frame_names(settings_.rx_frames)},
    {"tx_frames", frame_names(settings_.tx_frames)},
    {"trace.direction", trace_.direction()},
    {"trace.throttle", number(trace_.throttle())},
    {"event_log_size", std::to_string(settings_.event_log_size)},
    {"restart_delay", number(settings_.restart_delay) + " s"},
  };
  input.report = check_.report(rover_can_bus::steady_now());
  input.counts = counts_;
  input.brake = brake_;
  input.waiting_for_zero = waiting_for_zero_;
  input.events = events_.recent();
  input.now_ns = steady_ns();
  return BoardDump::render(input);
}

template class BoardNode<Stm32Fields>;
template class BoardNode<OdriveFields>;

}  // namespace rover_can_boards
