// The wiring of the supervisor node: its parameters, the rules, the links to the drivers and
// managers, the collectors, and the topics, services and timers.
#include "rover_can_bus/can_supervisor/can_supervisor_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rover_can_bus/common/clock_time.hpp"
#include "rover_can_bus/can_supervisor/collectors/boards/board_plans.hpp"
#include "rover_can_bus/can_supervisor/collectors/recorder/snapshot_names.hpp"
#include "rover_can_bus/can_supervisor/control/command_plan.hpp"
#include "rover_can_bus/can_supervisor/links/frame_topics.hpp"
#include "rover_can_bus/can_supervisor/live/supervisor_parameter_table.hpp"
#include "rover_can_bus/can_supervisor/plain_text.hpp"
#include "rover_can_bus/can_supervisor/status/status_message.hpp"
#include "rover_can_bus/can_supervisor/status/status_text.hpp"

namespace rover_can_bus::supervisor
{

using diagnostic_msgs::msg::DiagnosticArray;
using rover_msgs::msg::BoardHeartbeat;
using rover_msgs::msg::CanFrame;
using rover_msgs::msg::CanHealth;

namespace
{

rclcpp::QoS latched()
{
  return rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
}

bool silent(const HealthReading & health)
{
  return std::any_of(
    health.boards.begin(), health.boards.end(), [](const BoardReading & board) {
      return board.state == "lost" || board.state == "unhealthy";
    });
}

}  // namespace

CanSupervisorNode::CanSupervisorNode()
: rclcpp::Node("can_supervisor"),
  parameters_(*this, true),
  snapshot_("", -std::numeric_limits<double>::infinity())
{
  build();
  live_ = std::make_unique<LiveParameters>(
    get_node_parameters_interface(), get_node_base_interface(), get_node_timers_interface(),
    SupervisorParameterTable::build(parameters_), parameters_.settings().restart_delay,
    [this](const std::string & name, const rclcpp::ParameterValue & value) {
      apply_live(name, value);
    },
    [this]() {rebuild();});
  RCLCPP_INFO(get_logger(), "ready");
}

void CanSupervisorNode::build()
{
  const SupervisorSettings & s = parameters_.settings();
  rules_ = std::make_unique<CanSupervisor>(s.watches, s.times, s.keeper, get_name(), steady_now());
  group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  // its own timer and group: it keeps its rate beside the lifecycle poll and frame bursts
  publish_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  collect_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  const LinkLimits limits{s.ask_limit, s.change_limit, s.manager_wait};
  links_.clear();
  std::vector<std::string> names;
  for (const BusWatch & watch : s.watches) {
    links_.emplace_back(watch.bus, std::make_shared<BusLinks>(*this, watch, limits, group_));
    names.push_back(watch.bus);
  }
  status_ = create_publisher<DiagnosticArray>(s.status_topic, latched());
  rows_.clear();
  health_.clear();
  raw_.clear();
  beats_.clear();
  beats_.set_timeout(s.beat_timeout);
  snapshot_ = {"", -std::numeric_limits<double>::infinity()};
  machine_ = MachineReading();
  make_collectors();

  boards_.reset();
  if (s.board_details) {
    const BoardPlans plans(s.board_data.classes, s.board_data.devices);
    boards_ = std::make_unique<BoardCollector>(plans.of(s.board_data.hashes), s.board_options);
  }
  recorder_.reset();
  if (s.recorder) {
    std::vector<std::string> boards;
    for (const BoardDevice & device : s.board_data.devices) {
      boards.push_back(device.name);
    }
    recorder_ = std::make_unique<FlightRecorder>(
      boards, static_cast<std::size_t>(s.snapshot_frames), s.snapshot_window,
      SnapshotNames::folder(s.log_dir), static_cast<std::size_t>(s.snapshot_files));
  }
  trigger_ = std::make_unique<SnapshotTrigger>(get_name(), s.snapshot_holdoff);

  subscribe();
  control_service_ = create_service<CanControl>(
    s.control_service,
    [this](const CanControl::Request::SharedPtr request, CanControl::Response::SharedPtr response) {
      on_control(request, response);
    },
    rclcpp::ServicesQoS(), group_);
  snapshot_service_ = create_service<Trigger>(
    s.snapshot_service,
    [this](const Trigger::Request::SharedPtr request, Trigger::Response::SharedPtr response) {
      on_snapshot(request, response);
    },
    rclcpp::ServicesQoS(), group_);
  make_cycle_timer();
  make_publish_timer();
  make_collect_timer();
  RCLCPP_INFO(get_logger(), "supervising %s", join(names, ", ").c_str());
}

void CanSupervisorNode::rebuild()
{
  RCLCPP_INFO(get_logger(), "a parameter changed, rebuilding");
  try {
    parameters_.reload();
  } catch (const std::exception & error) {
    RCLCPP_ERROR(
      get_logger(), "restart refused, the node keeps running as before: %s", error.what());
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  cycle_timer_.reset();
  publish_timer_.reset();
  collect_timer_.reset();
  subscriptions_.clear();
  control_service_.reset();
  snapshot_service_.reset();
  status_.reset();
  for (const auto & link : links_) {
    link.second->give_up();
  }
  try {
    build();
  } catch (const std::exception & error) {
    RCLCPP_FATAL(get_logger(), "rebuild failed: %s", error.what());
    rclcpp::shutdown();
  }
}

void CanSupervisorNode::apply_live(const std::string & name, const rclcpp::ParameterValue & value)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (name == "restart_delay") {
    live_->set_restart_delay(value.get<double>());
  }
  if (!parameters_.update(name, value)) {
    return;
  }
  const SupervisorSettings & s = parameters_.settings();
  rules_->set_times(s.times);
  rules_->set_keeper_options(s.keeper);
  beats_.set_timeout(s.beat_timeout);
  if (boards_) {
    boards_->set_options(s.board_options);
  }
  if (recorder_) {
    recorder_->set_limits(
      static_cast<std::size_t>(s.snapshot_frames), s.snapshot_window,
      static_cast<std::size_t>(s.snapshot_files));
  }
  trigger_->set_holdoff(s.snapshot_holdoff);
  static const std::set<std::string> machine = {
    "interface_check", "controller_check", "power_check", "setup_command", "command_limit",
    "flat_after", "kernel_log", "log_lines", "log_window", "temperature_warn"};
  if (machine.count(name) > 0) {
    make_collectors();
  } else if (name == "period") {
    make_cycle_timer();
  } else if (name == "status_rate") {
    make_publish_timer();
  } else if (name == "collect_period") {
    make_collect_timer();
  }
}

void CanSupervisorNode::make_collectors()
{
  const SupervisorSettings & s = parameters_.settings();
  collectors_ = std::make_shared<CollectorSet>(s.watches, s.collectors, runner_, files_);
}

void CanSupervisorNode::make_cycle_timer()
{
  cycle_timer_ = create_wall_timer(
    period(parameters_.settings().period), [this]() {cycle();}, group_);
}

void CanSupervisorNode::make_publish_timer()
{
  publish_timer_ = create_wall_timer(
    period(1.0 / parameters_.settings().status_rate), [this]() {publish();}, publish_group_);
}

void CanSupervisorNode::make_collect_timer()
{
  collect_timer_ = create_wall_timer(
    period(parameters_.settings().collect_period), [this]() {collect();}, collect_group_);
}

void CanSupervisorNode::subscribe()
{
  const SupervisorSettings & s = parameters_.settings();
  subscriptions_.clear();
  rclcpp::SubscriptionOptions options;
  options.callback_group = group_;
  for (const BusWatch & watch : s.watches) {
    const std::string bus = watch.bus;
    subscriptions_.push_back(
      create_subscription<CanHealth>(
        watch.health_topic, latched(),
        [this, bus](CanHealth::ConstSharedPtr message) {on_health(bus, *message);}, options));
  }
  for (const FrameTopic & topic : FrameTopics::health(s.watches, s.health_topic)) {
    subscriptions_.push_back(
      create_subscription<BoardHeartbeat>(
        topic.topic, latched(),
        [this](BoardHeartbeat::ConstSharedPtr message) {on_beat(*message);}, options));
  }
  if (!boards_ && !recorder_) {
    return;
  }
  const rclcpp::QoS frames = rclcpp::QoS(
    rclcpp::KeepLast(static_cast<std::size_t>(s.frame_depth))).best_effort();
  for (const FrameTopic & topic : FrameTopics::of(s.watches, s.rx_topic, s.tx_topic)) {
    const std::string board = topic.board;
    const std::string way = topic.direction;
    subscriptions_.push_back(
      create_subscription<CanFrame>(
        topic.topic, frames,
        [this, board, way](CanFrame::ConstSharedPtr message) {on_frame(board, way, *message);},
        options));
  }
}

void CanSupervisorNode::on_health(const std::string & bus, const CanHealth & message)
{
  const double now = steady_now();
  HealthReading reading = HealthMessage::reading(message, this->now().nanoseconds() * 1e-9);
  std::lock_guard<std::mutex> lock(mutex_);
  try {
    if (boards_) {
      reading = with_restarts(std::move(reading), now);
    }
    raw_[bus] = {reading, now};
    health_[bus] = beats_.apply(std::move(reading), now);
    rules_->take_health(bus, health_[bus], now);
  } catch (const std::out_of_range &) {
    return;  // a bus that a rebuild left out
  }
}

HealthReading CanSupervisorNode::with_restarts(HealthReading reading, double now)
{
  for (BoardReading & board : reading.boards) {
    board.restarts_recent = boards_->restarts_recent(board.name, now);
  }
  return reading;
}

void CanSupervisorNode::on_beat(const BoardHeartbeat & message)
{
  const double delay = message.heartbeat_delay;
  std::lock_guard<std::mutex> lock(mutex_);
  const double now = steady_now();
  beats_.take(
    message.board, {message.ready, message.reason, std::isfinite(delay) ? delay : -1.0}, now);
  for (const auto & item : raw_) {  // the manager's time stays: a beat is no sign of the manager
    health_[item.first] = beats_.apply(item.second.first, now);
    rules_->take_health(item.first, health_[item.first], item.second.second);
  }
}

void CanSupervisorNode::on_frame(
  const std::string & board, const std::string & way, const CanFrame & message)
{
  const std::size_t length = std::min<std::size_t>(message.length, message.data.size());
  const std::vector<uint8_t> data(message.data.begin(), message.data.begin() + length);
  const double now = steady_now();
  std::lock_guard<std::mutex> lock(mutex_);
  if (boards_) {
    boards_->take(board, way, message.type, data, now);
  }
  if (recorder_) {
    recorder_->take(board, way, now, message.type, data);
  }
}

void CanSupervisorNode::on_state(
  const std::string & bus, const std::string & label, double asked)
{
  std::lock_guard<std::mutex> lock(mutex_);
  try {
    // the time of the ask: an answer to an ask sent before a step finished tells the state from
    // before it
    rules_->take_driver_state(bus, label, asked);
  } catch (const std::out_of_range &) {
    return;
  }
}

void CanSupervisorNode::on_step(const std::string & bus, Step step, bool success)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    try {
      rules_->step_done(bus, step, success, steady_now());
    } catch (const std::out_of_range &) {
      return;
    }
  }
  const std::string text = bus + ": " + step_name(step) + (success ? " done" : " failed");
  if (success) {
    RCLCPP_INFO(get_logger(), "%s", text.c_str());
  } else {
    RCLCPP_WARN(get_logger(), "%s", text.c_str());
  }
}

void CanSupervisorNode::cycle()
{
  Links links;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    links = links_;
  }
  const double now = steady_now();
  for (const auto & entry : links) {
    const std::string bus = entry.first;
    entry.second->expire(now);
    entry.second->ask_state(
      now, [this, bus, now](const std::string & label) {on_state(bus, label, now);});
  }
  std::vector<BusStep> steps;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    steps = rules_->steps(steady_now());
  }
  for (const BusStep & entry : steps) {
    const std::string bus = entry.first;
    const Step step = entry.second;
    const auto link = links_of(bus);
    if (link) {
      link->change_state(
        steady_now(), step, [this, bus, step](bool success) {on_step(bus, step, success);});
    }
  }
}

void CanSupervisorNode::collect()
{
  const double now = steady_now();
  std::shared_ptr<CollectorSet> collectors;
  std::map<std::string, bool> expecting_traffic;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    collectors = collectors_;
    for (const auto & item : health_) {
      expecting_traffic[item.first] = silent(item.second);
    }
  }
  const MachineReading reading = collectors->collect(now, expecting_traffic);
  std::lock_guard<std::mutex> lock(mutex_);
  machine_ = reading;
}

void CanSupervisorNode::publish()
{
  const double now = steady_now();
  std::vector<Row> rows;
  rclcpp::Publisher<DiagnosticArray>::SharedPtr status;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    rows = rules_->rows(now, machine_.reports, details(now), machine_.system, noticed(now));
    rows_ = rows;
    status = status_;
    const auto reason = recorder_ ? trigger_->check(rows, now) : std::nullopt;
    if (reason) {
      try {
        take_snapshot(*reason, rows, now);
      } catch (const std::exception & error) {
        RCLCPP_ERROR(get_logger(), "snapshot failed: %s", error.what());
      }
    }
  }
  if (status) {
    status->publish(StatusArray::of(rows, this->now()));
  }
}

std::map<std::string, Report> CanSupervisorNode::details(double now)
{
  std::map<std::string, Report> found;
  if (!boards_) {
    return found;
  }
  for (const auto & item : health_) {
    for (const BoardReading & board : item.second.boards) {
      found[board.name] = boards_->detail(board.name, board.state, board.heartbeat_delay, now);
    }
  }
  return found;
}

std::string CanSupervisorNode::noticed(double now) const
{
  const bool recent = now - snapshot_.second <= parameters_.settings().snapshot_notice;
  return recent ? snapshot_.first : "";
}

std::string CanSupervisorNode::take_snapshot(
  const std::string & reason, const std::vector<Row> & rows, double now)
{
  const std::string report = StatusText::report(rows, get_name());
  const std::string path = recorder_->snapshot(reason, SnapshotNames::stamp(), now, report);
  snapshot_ = {path, now};
  RCLCPP_WARN(get_logger(), "snapshot of the last frames: %s", path.c_str());
  return path;
}

void CanSupervisorNode::on_snapshot(
  const Trigger::Request::SharedPtr /*request*/, Trigger::Response::SharedPtr response)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!recorder_) {
    response->success = false;
    response->message = "the recorder is off (recorder: false)";
    return;
  }
  try {
    response->message = take_snapshot("requested", rows_, steady_now());
    response->success = true;
  } catch (const std::exception & error) {
    response->success = false;
    response->message = error.what();
  }
}

std::shared_ptr<BusLinks> CanSupervisorNode::links_of(const std::string & bus) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto & entry : links_) {
    if (entry.first == bus) {
      return entry.second;
    }
  }
  return nullptr;
}

void CanSupervisorNode::on_control(
  const CanControl::Request::SharedPtr request, CanControl::Response::SharedPtr response)
{
  CommandPlan plan;
  std::vector<Row> rows;
  double timeout = 0.0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    plan = rules_->plan(request->action, request->boards, request->bus);
    rows = rows_;
    timeout = parameters_.settings().command_timeout;
  }
  if (!plan.error.empty()) {
    response->success = false;
    response->message = plan.error;
    return;
  }
  if (plan.action == "status") {
    const std::set<std::string> boards(request->boards.begin(), request->boards.end());
    response->success = true;
    response->message = join(StatusText::lines(rows, get_name(), boards, request->bus), "\n");
    return;
  }
  std::vector<BusAnswer> results;
  std::map<std::string, bool> success_of;
  try {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      rules_->begin(plan);
    }
    for (const Forward & forward : plan.forwards) {
      const auto link = links_of(forward.bus);
      if (!link) {
        continue;
      }
      results.push_back(link->control(plan.action, forward.boards, timeout));
      success_of[forward.bus] = results.back().success;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    rules_->finish(plan, success_of);
  } catch (const std::out_of_range &) {
    RCLCPP_WARN(get_logger(), "the buses changed during the command");
  }
  const Answer answer = combine(results);
  response->success = answer.success;
  response->message = answer.text;
}

}  // namespace rover_can_bus::supervisor
