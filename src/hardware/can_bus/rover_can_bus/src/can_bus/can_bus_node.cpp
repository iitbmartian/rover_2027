// The CAN bus as a lifecycle component. Configure reads the parameters, activate opens the bus,
// deactivate, shutdown and exit send the safe frames before the bus closes. The service set_boards
// (its name is a parameter) stops and starts single boards, the choice holds while the process
// runs.
// Every value and name comes from configs/can; a parameter that is not set stops the node.
//
// Parameters change while the node runs. The live ones (BusParameterTable) take effect at once.
// A change of any other one restarts the node itself after restart_delay: deactivate, cleanup,
// configure and activate when it was active, cleanup and configure when it was inactive. The
// safe frames go out on the deactivate.
//
// For debugging it publishes the counts and timings of the bus (CanBusStats, the topic and rate are
// parameters), answers the dump service with the driver's state as text, keeps the last events in
// an EventLog and logs the frames of the boards in trace.boards. Each part logs under a child of
// the node's logger (rx, tx, watchdog, link, heartbeat), so its level can be set on its own.
//
// This file only wires the parts together: BusParameters (parameters), LiveParameters (changes),
// BoardTopics (topics), TxCheck (what may be sent), BoardGateService (set_boards), Driver (the
// bus), BusDiagnostics (diagnostics), BusStatsMessage (bus_stats), DriverDump (dump), EventLog and
// FrameTrace.
#include <algorithm>
#include <chrono>
#include <iterator>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rover_can_bus/board_rules/bus_map.hpp"
#include "rover_can_bus/can_bus/bus_parameters.hpp"
#include "rover_can_bus/board_rules/value_checks.hpp"
#include "rover_can_bus/can_bus/bus_settings.hpp"
#include "rover_can_bus/can_bus/driver/driver.hpp"
#include "rover_can_bus/can_bus/heartbeat/heartbeats.hpp"
#include "rover_can_bus/can_bus/live/bus_parameter_table.hpp"
#include "rover_can_bus/can_bus/report/bus_diagnostics.hpp"
#include "rover_can_bus/can_bus/report/bus_stats_message.hpp"
#include "rover_can_bus/can_bus/report/driver_dump.hpp"
#include "rover_can_bus/can_bus/report/event_log.hpp"
#include "rover_can_bus/can_bus/report/frame_trace.hpp"
#include "rover_can_bus/can_bus/threads/cpu_affinity.hpp"
#include "rover_can_bus/can_bus/threads/steady_time.hpp"
#include "rover_can_bus/can_bus/topics/board_gate_service.hpp"
#include "rover_can_bus/can_bus/topics/board_topics.hpp"
#include "rover_can_bus/can_bus/topics/tx_check.hpp"
#include "rover_can_bus/frame/bus.hpp"
#include "rover_can_bus/frame/interface_counters.hpp"
#include "rover_can_bus/frame/socket_can.hpp"
#include "rover_can_bus/parameters/live_parameters.hpp"
#include "rover_msgs/msg/can_bus_stats.hpp"
#include "rover_msgs/msg/can_frame.hpp"
#include "rover_msgs/srv/can_boards.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace rover_can_bus
{

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
using CanBoards = rover_msgs::srv::CanBoards;
using CanBusStats = rover_msgs::msg::CanBusStats;
using CanFrame = rover_msgs::msg::CanFrame;
using diagnostic_msgs::msg::DiagnosticArray;
using State = rclcpp_lifecycle::State;
using Trigger = std_srvs::srv::Trigger;

namespace
{

const char * reason_text(RefusalReason reason)
{
  return reason == RefusalReason::kWrongNode ? "node_id is not this board's" :
         reason == RefusalReason::kNotInClass ? "not in the class of this board" :
         "wrong length";
}

}  // namespace

class CanBusNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit CanBusNode(const rclcpp::NodeOptions & options)
  : rclcpp_lifecycle::LifecycleNode("can_bus", options),  // the launch gives the real name
    parameters_(*this),
    gate_service_(get_logger(), parameters_.devices(), parameters_.stopped_at_start()),
    diagnostics_(get_name(), parameters_.settings()),
    events_(static_cast<std::size_t>(std::max<int64_t>(parameters_.settings().event_log_size, 0))),
    rx_log_(get_logger().get_child("rx")), tx_log_(get_logger().get_child("tx")),
    watchdog_log_(get_logger().get_child("watchdog")), link_log_(get_logger().get_child("link")),
    heartbeat_log_(get_logger().get_child("heartbeat"))
  {
    make_endpoints();

    live_ = std::make_unique<LiveParameters>(
      get_node_parameters_interface(), get_node_base_interface(), get_node_timers_interface(),
      BusParameterTable::build(parameters_), parameters_.settings().restart_delay,
      [this](const std::string & name, const rclcpp::ParameterValue & value) {
        apply_live(name, value);
      },
      [this]() {restart_self();});

    // SIGINT and SIGTERM shut the context down: the safe frames go out before anything else ends.
    shutdown_handle_ = get_node_base_interface()->get_context()->add_pre_shutdown_callback(
      [this]() {
        std::lock_guard<std::mutex> lock(mutex_);
        exiting_ = true;
        driver_.reset();
      });

    if (parameters_.autostart()) {
      // from a timer, so that loading the component returns first
      autostart_timer_ = create_wall_timer(
        std::chrono::seconds(0), [this]() {
          autostart_timer_->cancel();
          if (configure().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE ||
          activate().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
          {
            RCLCPP_ERROR(get_logger(), "autostart failed, the bus is not running");
          }
        });
    }
  }

  ~CanBusNode() override
  {
    // waits for a running shutdown callback, so call it without holding mutex_
    get_node_base_interface()->get_context()->remove_pre_shutdown_callback(shutdown_handle_);
    stop_driver();
  }

  CallbackReturn on_configure(const State &) override
  {
    try {
      configure_bus();
    } catch (const std::exception & error) {
      error_ = std::string("bad parameter ") + error.what();
      RCLCPP_ERROR(get_logger(), "%s", error_.c_str());
      release();
      return CallbackReturn::FAILURE;
    }
    error_.clear();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const State & state) override
  {
    LifecycleNode::on_activate(state);
    std::lock_guard<std::mutex> lock(mutex_);
    if (exiting_) {
      return CallbackReturn::FAILURE;
    }
    try {
      start_driver();
    } catch (const std::exception & error) {
      error_ = std::string("cannot start the driver: ") + error.what();
      RCLCPP_ERROR(get_logger(), "%s", error_.c_str());
      driver_.reset();
      return CallbackReturn::ERROR;
    }
    error_.clear();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const State & state) override
  {
    stop_driver();  // safe frames, then the receive thread ends
    LifecycleNode::on_deactivate(state);
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(const State &) override
  {
    release();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const State &) override
  {
    release();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_error(const State &) override
  {
    release();
    return CallbackReturn::SUCCESS;
  }

private:
  // The services, the diagnostics and the statistics, in any state: a choice made while not active
  // applies at the next activation. They are made here and not in configure: a node that is not
  // configured or not active reports too, so the publishers are not lifecycle ones either. With a
  // rate or depth that cannot be used there is no report, and configure refuses the node saying
  // why. The statistics are published only while the driver runs.
  void make_endpoints()
  {
    set_boards_.reset();
    set_boards_ = create_service<CanBoards>(
      parameters_.set_boards_service(),
      [this](CanBoards::Request::ConstSharedPtr request, CanBoards::Response::SharedPtr response) {
        gate_service_.handle(*request, *response, mutex_, driver_, topics_);
      });
    dump_service_.reset();
    dump_service_ = create_service<Trigger>(
      parameters_.dump_service(),
      [this](Trigger::Request::ConstSharedPtr, Trigger::Response::SharedPtr response) {
        dump(*response);
      });
    std::lock_guard<std::mutex> lock(mutex_);
    events_.set_capacity(static_cast<std::size_t>(std::max<int64_t>(
        parameters_.settings().event_log_size, 0)));
    diagnostics_timer_.reset();
    diagnostics_publisher_.reset();
    stats_timer_.reset();
    stats_publisher_.reset();
    // A node with a bad parameter reports it: a bad diagnostics_depth keeps the latest report,
    // and configure refuses the node saying why.
    const DriverSettings & settings = parameters_.settings();
    const bool depth_ok = settings.diagnostics_depth >= 1 && settings.diagnostics_depth <= kMany;
    const std::size_t depth = depth_ok ? static_cast<std::size_t>(settings.diagnostics_depth) : 1u;
    if (report_period() > 0.0 && !parameters_.diagnostics_topic().empty()) {
      diagnostics_publisher_ = rclcpp::create_publisher<DiagnosticArray>(
        *this, parameters_.diagnostics_topic(), rclcpp::QoS(depth));
      make_report_timer();
    }
    if (parameters_.error().empty() && settings.stats_depth >= 1 && settings.stats_depth <= kMany &&
      settings.stats_rate > 0.0 && settings.stats_rate <= 1e6)
    {
      stats_publisher_ = rclcpp::create_publisher<CanBusStats>(
        *this, parameters_.bus_stats_topic(),
        rclcpp::QoS(static_cast<std::size_t>(settings.stats_depth)));
      make_stats_timer();
    }
  }

  // Call with mutex_ held.
  void make_stats_timer()
  {
    stats_timer_ = create_wall_timer(
      std::chrono::nanoseconds(to_ns(1.0 / parameters_.settings().stats_rate)),
      [this]() {publish_stats();});
  }

  // Seconds between reports: 1 / diagnostics_rate, or warn_period while the rate is bad, 0 when
  // both are bad.
  double report_period() const
  {
    const DriverSettings & settings = parameters_.settings();
    if (settings.diagnostics_rate > 0.0 && settings.diagnostics_rate <= 1e6) {
      return 1.0 / settings.diagnostics_rate;
    }
    if (settings.warn_period > 0.0 && settings.warn_period <= 1e6) {
      return settings.warn_period;
    }
    return 0.0;
  }

  // Call with mutex_ held.
  void make_report_timer()
  {
    diagnostics_timer_ = create_wall_timer(
      std::chrono::nanoseconds(to_ns(report_period())), [this]() {report();});
  }

  // Call with mutex_ held, with heartbeats_ set.
  void make_heartbeat_timer()
  {
    heartbeat_timer_ = create_wall_timer(
      std::chrono::nanoseconds(to_ns(parameters_.settings().heartbeat_tick)),
      [this]() {send_heartbeats();});
  }

  // A live parameter was set: the settings, the running driver, the heartbeats and the timers
  // take the new value.
  void apply_live(const std::string & name, const rclcpp::ParameterValue & value)
  {
    if (name == "restart_delay") {
      live_->set_restart_delay(value.get<double>());
    }
    std::lock_guard<std::mutex> lock(mutex_);
    parameters_.update(name, value);
    try {
      if (driver_) {
        driver_->set_live(make_options());
      }
      if (heartbeats_ && map_) {
        parameters_.apply_heartbeats(*heartbeats_, *map_);
      }
      if (trace_ && name.rfind("trace.", 0) == 0) {
        const DriverSettings & settings = parameters_.settings();
        trace_->set(settings.trace_boards, settings.trace_direction, settings.trace_throttle);
      }
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_logger(), "live parameter %s not applied: %s", name.c_str(), error.what());
    }
    if (name == "diagnostics_rate" && diagnostics_timer_) {
      make_report_timer();
    }
    if (name == "stats_rate" && stats_timer_) {
      make_stats_timer();
    }
    if (name == "heartbeat_tick" && heartbeat_timer_) {
      make_heartbeat_timer();
    }
  }

  // A restart parameter was set and restart_delay has passed: the node goes through its own
  // transitions and reads every parameter again.
  void restart_self()
  {
    using Id = lifecycle_msgs::msg::State;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (exiting_) {
        return;
      }
    }
    const uint8_t before = get_current_state().id();
    RCLCPP_INFO(get_logger(), "a parameter changed, restarting");
    events_.add("a parameter changed, restarting", steady_ns());
    if (before == Id::PRIMARY_STATE_ACTIVE) {
      if (!went(deactivate(), Id::PRIMARY_STATE_INACTIVE)) {
        return;
      }
    }
    if (before != Id::PRIMARY_STATE_UNCONFIGURED) {
      if (!went(cleanup(), Id::PRIMARY_STATE_UNCONFIGURED)) {
        return;
      }
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      parameters_.reload();
    }
    make_endpoints();
    if (before == Id::PRIMARY_STATE_UNCONFIGURED) {
      return;
    }
    if (!went(configure(), Id::PRIMARY_STATE_INACTIVE)) {
      return;
    }
    if (before == Id::PRIMARY_STATE_ACTIVE) {
      went(activate(), Id::PRIMARY_STATE_ACTIVE);
    }
  }

  bool went(const State & reached, uint8_t wanted)
  {
    if (reached.id() == wanted) {
      return true;
    }
    RCLCPP_ERROR(get_logger(), "restart stopped in state %s", reached.label().c_str());
    return false;
  }

  // Wall timer: sends what is due. Only while the driver runs.
  void send_heartbeats()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!driver_ || !heartbeats_) {
      return;
    }
    for (const Frame & frame : heartbeats_->due(steady_ns())) {
      if (driver_->send(frame, Kind::kCommand)) {
        ++heartbeats_sent_;
        const int node = id_node(frame.id, static_cast<int>(parameters_.settings().id_shift));
        ++driver_->board_counters(static_cast<uint8_t>(node)).heartbeats;
        RCLCPP_DEBUG(heartbeat_log_, "heartbeat to %s", board_name(node).c_str());
      }  // else: the board is stopped or the bus is lost, refused and counted by the driver
    }
  }

  void configure_bus()
  {
    if (!parameters_.error().empty()) {
      throw std::invalid_argument(parameters_.error());
    }
    const DriverSettings & settings = parameters_.settings();
    check_settings(settings);
    if (!parameters_.unknown_at_start().empty()) {
      throw std::invalid_argument("start_boards: unknown board " + parameters_.unknown_at_start());
    }
    std::vector<std::string> traced;  // an empty name is no board: it switches the trace off
    std::copy_if(
      settings.trace_boards.begin(), settings.trace_boards.end(), std::back_inserter(traced),
      [](const std::string & name) {return !name.empty();});
    const std::string unknown_traced = unknown_boards(parameters_.devices(), traced);
    if (!unknown_traced.empty()) {
      throw std::invalid_argument("trace.boards: unknown board " + unknown_traced);
    }
    map_.emplace(settings.id_shift, parameters_.classes(), parameters_.devices());
    tx_check_.emplace(*map_, static_cast<int>(settings.id_shift));

    auto heartbeats = std::make_unique<Heartbeats>(parameters_.build_heartbeats(*map_));
    const bool beats = !heartbeats->empty();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      heartbeats_ = std::move(heartbeats);
      if (beats) {
        make_heartbeat_timer();
      }
    }

    trace_ = std::make_unique<FrameTrace>(
      [this](TraceDirection direction, const std::string & line) {
        const rclcpp::Logger & logger = direction == TraceDirection::kRx ? rx_log_ : tx_log_;
        RCLCPP_INFO(logger, "%s", line.c_str());
      },
      static_cast<int>(settings.id_shift));
    trace_->set(settings.trace_boards, settings.trace_direction, settings.trace_throttle);

    topics_ = std::make_unique<BoardTopics>(
      *this, settings, parameters_.devices(), map_->node_ids(), heartbeats_.get(), trace_.get(),
      [this](const Board & board, const CanFrame & msg) {on_tx(board, msg);});
  }

  // The options of a driver, read from the settings.
  DriverOptions make_options() const
  {
    const DriverSettings & settings = parameters_.settings();
    DriverOptions options;
    options.command_timeout_ns = to_ns(settings.command_timeout);
    options.reconnect_ns = to_ns(settings.reconnect_period);
    options.event_queue = static_cast<std::size_t>(settings.event_queue);
    options.rx_batch = static_cast<std::size_t>(settings.rx_batch);
    options.rx_timing = settings.rx_timing;
    options.rx_priority = static_cast<int>(settings.rx_priority);
    options.tx_priority = static_cast<int>(settings.tx_priority);
    options.rx_cpus = parse_cpu_list("rx_cpus", settings.rx_cpus);
    options.tx_cpus = parse_cpu_list("tx_cpus", settings.tx_cpus);
    options.id_shift = static_cast<int>(settings.id_shift);
    options.board_silent_ns = to_ns(settings.silent_after);  // a board heard again has restarted
    options.cancels = map_->cancels();
    options.retry_pause_ns = to_ns(settings.retry_pause);
    options.retry_for_ns = to_ns(settings.retry_for);
    options.report_every_ns = to_ns(settings.report_every);
    options.safe_retry_every_ns = to_ns(settings.safe_retry_every);
    options.receive_wait_ns = to_ns(settings.receive_wait);
    options.link_wait_ns = to_ns(settings.link_wait);
    options.send_tick_min_ns = to_ns(settings.send_tick_min);
    options.send_tick_max_ns = to_ns(settings.send_tick_max);
    return options;
  }

  // Call with mutex_ held.
  void start_driver()
  {
    const DriverSettings & settings = parameters_.settings();
    const DriverOptions options = make_options();

    SocketOptions socket;
    socket.channel = settings.channel;
    socket.rx_buffer = static_cast<int>(settings.rx_buffer);
    socket.node_ids = map_->node_ids();
    socket.id_shift = static_cast<int>(settings.id_shift);

    restart_counts();
    driver_ = std::make_unique<Driver>(
      options, map_->safe_rules(),
      [socket](std::string & why) {return open_socket_can(socket, why);},
      [this](const Frame & frame) {topics_->on_rx(frame);},
      [logger = link_log_](const std::string & text) {
        RCLCPP_WARN(logger, "%s", text.c_str());
      },
      [this](const DriverEvent & event) {on_driver_event(event);});
    gate_service_.apply(*driver_, *topics_);
    driver_->start();
    events_.add("driver started on " + settings.channel, steady_ns());
    RCLCPP_INFO(
      get_logger(), "running on %s with %zu boards", settings.channel.c_str(),
      topics_->boards().size());
  }

  // What the report counts starts again with a driver.
  void restart_counts()
  {
    topics_->reset_counts();
    refused_ = 0;
    heartbeats_sent_ = 0;
    diagnostics_.restart();
  }

  void stop_driver()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (driver_) {
      events_.add("driver stopped", steady_ns());
    }
    driver_.reset();  // stops it
  }

  void release()
  {
    stop_driver();
    topics_.reset();
    trace_.reset();
    heartbeat_timer_.reset();
    heartbeats_.reset();
    tx_check_.reset();
    map_.reset();
  }

  void on_tx(const Board & board, const CanFrame & msg)
  {
    const int64_t arrived_ns = steady_ns();
    std::lock_guard<std::mutex> lock(mutex_);
    if (!driver_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), warn_period_ms(),
        "not active, frame for %s dropped", board.name.c_str());
      return;
    }
    const auto result = tx_check_->check(
      board.node_id, msg.node_id, msg.type, msg.length, msg.data);
    if (const auto * refusal = std::get_if<Refusal>(&result)) {
      ++refused_;
      driver_->board_counters(board.node_id).refuse(refusal->reason);
      events_.add(
        "refused on the tx topic of " + board.name + ": " + reason_text(refusal->reason),
        steady_ns());
      RCLCPP_WARN_THROTTLE(
        tx_log_, *get_clock(), warn_period_ms(),
        "refused on the tx topic of %s, node %u type %u: %s",
        board.name.c_str(), msg.node_id, msg.type, reason_text(refusal->reason));
      return;
    }
    Frame frame = std::get<Accepted>(result).frame;
    frame.arrived_ns = arrived_ns;
    if (trace_) {
      trace_->tx(board.name, frame, arrived_ns);
    }
    // a stopped board refuses too, which the driver counts: not worth a warning
    if (!driver_->send(frame, std::get<Accepted>(result).kind) &&
      driver_->board_enabled(board.node_id))
    {
      RCLCPP_WARN_THROTTLE(
        tx_log_, *get_clock(), warn_period_ms(),
        "node %u type %u not taken, event queue full", msg.node_id, msg.type);
    }
  }

  int64_t warn_period_ms() const
  {
    return static_cast<int64_t>(parameters_.settings().warn_period * 1000.0);
  }

  // The name of a board by its node id, "node <id>" for one that is not listed. From any thread.
  std::string board_name(int node_id) const
  {
    const Board * board =
      topics_ && node_id >= 0 && node_id < 256 ? topics_->board_of(static_cast<uint8_t>(node_id)) :
      nullptr;
    return board ? board->name : "node " + std::to_string(node_id);
  }

  // From the threads of the driver: takes no lock of the node, as stopping the driver holds it
  // while it joins them.
  void on_driver_event(const DriverEvent & event)
  {
    const std::string text =
      event.board >= 0 ? board_name(event.board) + ": " + event.text : event.text;
    events_.add(text, steady_ns());
    switch (event.source) {
      case EventSource::kLink:
        RCLCPP_INFO(link_log_, "%s", text.c_str());
        break;
      case EventSource::kRx:
        RCLCPP_INFO(rx_log_, "%s", text.c_str());
        break;
      case EventSource::kTx:
        RCLCPP_INFO(tx_log_, "%s", text.c_str());
        break;
      case EventSource::kWatchdog:
        RCLCPP_DEBUG(watchdog_log_, "%s", text.c_str());
        break;
    }
  }

  // Wall timer of stats_rate: the counts and timings of the bus, only while the driver runs.
  void publish_stats()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!driver_ || !stats_publisher_) {
      return;
    }
    const DriverStats stats = driver_->stats();
    events_.note_bus_off(stats.bus_off, steady_ns());
    std::vector<BoardName> boards;
    for (const auto & board : topics_->boards()) {
      boards.push_back(BoardName{board->name, board->node_id});
    }
    const std::string & channel = parameters_.settings().channel;
    CanBusStats msg = BusStatsMessage::build(
      channel, stats, adapter_lost(channel), level_, boards);
    msg.header.stamp = now();
    stats_publisher_->publish(msg);
  }

  // The dump service: the driver's settings, state, counts and recent events as text.
  void dump(Trigger::Response & response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    DumpInput input;
    input.node = get_name();
    input.state = get_current_state().label() + (error_.empty() ? "" : " (" + error_ + ")");
    input.settings = parameters_.settings();
    input.running = driver_ != nullptr;
    if (driver_) {
      input.stats = driver_->stats();
    }
    if (topics_) {
      for (const auto & board : topics_->boards()) {
        DumpBoard row;
        row.name = board->name;
        row.node_id = board->node_id;
        row.stopped = gate_service_.is_stopped(board->name);
        const auto found = input.stats.boards.find(board->node_id);
        if (found != input.stats.boards.end()) {
          row.counts = found->second;
        }
        input.boards.push_back(row);
      }
    }
    input.events = events_.recent();
    input.now_ns = steady_ns();
    response.success = true;
    response.message = DriverDump::render(input);
  }

  void report()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto status = driver_ ?
      diagnostics_.running(driver_->stats(), *topics_, gate_service_, refused_, heartbeats_sent_) :
      diagnostics_.inactive(gate_service_, error_, map_.has_value());
    DiagnosticArray array;
    array.header.stamp = now();
    level_ = status.level;
    array.status.push_back(status);
    diagnostics_publisher_->publish(array);
  }

  BusParameters parameters_;
  BoardGateService gate_service_;
  BusDiagnostics diagnostics_;
  EventLog events_;
  rclcpp::Logger rx_log_;
  rclcpp::Logger tx_log_;
  rclcpp::Logger watchdog_log_;
  rclcpp::Logger link_log_;
  rclcpp::Logger heartbeat_log_;
  std::string error_;  // why configure or activate failed, for diagnostics
  std::optional<BusMap> map_;
  std::optional<TxCheck> tx_check_;

  // Fixed while a driver exists, so the receive thread reads them without a lock. The trace comes
  // before the topics, which use it.
  std::unique_ptr<FrameTrace> trace_;
  std::unique_ptr<BoardTopics> topics_;
  std::unique_ptr<Heartbeats> heartbeats_;  // heard() is the receive thread's, due() the timer's

  std::unique_ptr<LiveParameters> live_;
  rclcpp::Service<CanBoards>::SharedPtr set_boards_;
  rclcpp::Service<Trigger>::SharedPtr dump_service_;
  rclcpp::Publisher<DiagnosticArray>::SharedPtr diagnostics_publisher_;
  rclcpp::Publisher<CanBusStats>::SharedPtr stats_publisher_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
  rclcpp::TimerBase::SharedPtr stats_timer_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
  rclcpp::TimerBase::SharedPtr autostart_timer_;
  rclcpp::PreShutdownCallbackHandle shutdown_handle_;

  std::mutex mutex_;  // driver_ and exiting_: the shutdown callback runs in another thread
  bool exiting_ = false;
  uint64_t refused_ = 0;  // unknown (node, type) or wrong length
  uint64_t heartbeats_sent_ = 0;  // taken by the driver
  uint8_t level_ = 0;  // of the newest diagnostics: 0 ok, 1 warn, 2 error
  std::unique_ptr<Driver> driver_;  // last: ends first, while all it uses still exists
};

}  // namespace rover_can_bus

RCLCPP_COMPONENTS_REGISTER_NODE(rover_can_bus::CanBusNode)
