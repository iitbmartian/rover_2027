// can_manager: listens to the CAN bus beside the driver, in its own process, and reports the health
// and traffic of the boards. It never sends a frame. Start, stop and restart go to the driver.
#include <algorithm>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "lifecycle_msgs/msg/transition.hpp"
#include "lifecycle_msgs/srv/change_state.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_can/bus.hpp"
#include "rover_can/control.hpp"
#include "rover_can/csv_log.hpp"
#include "rover_can/health.hpp"
#include "rover_msgs/msg/board_health.hpp"
#include "rover_msgs/msg/can_health.hpp"
#include "rover_msgs/srv/can_boards.hpp"
#include "rover_msgs/srv/can_control.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace rover_can
{

using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
using lifecycle_msgs::srv::ChangeState;
using lifecycle_msgs::srv::GetState;
using rover_msgs::msg::BoardHealth;
using rover_msgs::msg::CanHealth;
using rover_msgs::srv::CanBoards;
using rover_msgs::srv::CanControl;
using std_srvs::srv::Trigger;

namespace
{

constexpr int kReadBatch = 64;
constexpr int kBatchesPerPoll = 100;  // a flooded bus must not keep the node from its other work
constexpr double kOldestFrame = 1.0;  // s a frame may have waited in the socket, for its time
constexpr int kWarnPeriodMs = 5000;

double steady_now()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

int64_t system_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}

std::chrono::nanoseconds period(double s)
{
  return std::chrono::nanoseconds(static_cast<int64_t>(s * 1e9));
}

std::string number(double value)
{
  char text[32];
  std::snprintf(text, sizeof(text), "%.3f", value);
  return text;
}

uint64_t to_count(const std::string & text)
{
  try {
    return std::stoull(text);
  } catch (const std::exception &) {
    return 0;
  }
}

// The driver's services, called without waiting.
class RosLinks : public DriverLinks
{
public:
  RosLinks(
    rclcpp::Node & node, const std::string & get_state, const std::string & change_state,
    const std::string & set_boards)
  : node_(node),
    state_(node.create_client<GetState>(get_state)),
    change_(node.create_client<ChangeState>(change_state)),
    boards_(node.create_client<CanBoards>(set_boards)) {}

  // when the driver last said it changed something: what it reported before that is old
  const rclcpp::Time & changed() const {return changed_;}

  void get_state(std::function<void(std::optional<StackState>)> done) override
  {
    if (!state_->service_is_ready()) {
      done(std::nullopt);
      return;
    }
    state_->async_send_request(
      std::make_shared<GetState::Request>(),
      [done](rclcpp::Client<GetState>::SharedFuture future) {
        using State = lifecycle_msgs::msg::State;
        switch (future.get()->current_state.id) {
          case State::PRIMARY_STATE_UNCONFIGURED: done(StackState::kUnconfigured); break;
          case State::PRIMARY_STATE_INACTIVE: done(StackState::kInactive); break;
          case State::PRIMARY_STATE_ACTIVE: done(StackState::kActive); break;
          default: done(StackState::kOther);
        }
      });
  }

  void change_state(rover_can::Transition transition, std::function<void(bool)> done) override
  {
    if (!change_->service_is_ready()) {
      done(false);
      return;
    }
    using Id = lifecycle_msgs::msg::Transition;
    auto request = std::make_shared<ChangeState::Request>();
    request->transition.id =
      transition == rover_can::Transition::kConfigure ? Id::TRANSITION_CONFIGURE :
      transition == rover_can::Transition::kActivate ? Id::TRANSITION_ACTIVATE :
      Id::TRANSITION_DEACTIVATE;
    change_->async_send_request(
      request, [this, done](rclcpp::Client<ChangeState>::SharedFuture future) {
        changed_ = node_.now();
        done(future.get()->success);
      });
  }

  void set_boards(
    const std::vector<std::string> & boards, bool enable,
    std::function<void(bool, const std::string &)> done) override
  {
    if (!boards_->service_is_ready()) {
      done(false, std::string(boards_->get_service_name()) + " is not available");
      return;
    }
    auto request = std::make_shared<CanBoards::Request>();
    request->boards = boards;
    request->enable = enable;
    boards_->async_send_request(
      request, [this, done](rclcpp::Client<CanBoards>::SharedFuture future) {
        changed_ = node_.now();
        done(future.get()->success, future.get()->message);
      });
  }

  void give_up() override
  {
    state_->prune_pending_requests();
    change_->prune_pending_requests();
    boards_->prune_pending_requests();
  }

private:
  rclcpp::Node & node_;
  rclcpp::Client<GetState>::SharedPtr state_;
  rclcpp::Client<ChangeState>::SharedPtr change_;
  rclcpp::Client<CanBoards>::SharedPtr boards_;
  rclcpp::Time changed_{0, 0, RCL_ROS_TIME};
};

}  // namespace

class CanManagerNode : public rclcpp::Node
{
public:
  CanManagerNode()
  : rclcpp::Node("can_manager_can0")
  {
    socket_.channel = declare("channel", std::string("can0"), "CAN interface");
    socket_.rx_buffer = static_cast<int>(
      declare("rx_buffer", int64_t{4194304}, "bytes of socket receive buffer"));
    MonitorOptions options;
    options.id_shift = declare("id_shift", options.id_shift, "bus id = node << id_shift | type");
    options.bitrate = declare("bitrate", options.bitrate, "bit/s, for the load estimate");
    options.stuff_factor = declare("stuff_factor", options.stuff_factor, "added by bit stuffing");
    options.good_before_healthy = declare(
      "good_before_healthy", options.good_before_healthy, "good ones in a row before healthy");
    reconnect_period_ = positive("reconnect_period", 0.5, "s between attempts to open the bus");
    const double poll = positive("poll_period", 0.005, "s between reads of the socket");
    const double publish_rate = positive("publish_rate", 2.0, "Hz of the health topic");
    const double rate_period = positive("rate_period", 1.0, "s of a rate window");
    driver_node_ = declare("driver_node", std::string("can_bus_can0"), "name of the driver");
    driver_timeout_ = positive("driver_timeout", 2.0, "s without diagnostics: driver gone");

    monitor_ = std::make_unique<BusMonitor>(options, declare_boards(), steady_now());
    since_.assign(monitor_->boards().size(), now());

    ControlOptions control;
    control.timeout = declare("control_timeout", control.timeout, "s for an answer");
    control.restart_pause = declare("restart_pause", control.restart_pause, "s inside a restart");
    control.reapply_period = declare(
      "reapply_period", control.reapply_period, "s between attempts to apply the boards again");
    links_ = std::make_unique<RosLinks>(
      *this,
      name("get_state_service", "can_bus_can0/get_state"),
      name("change_state_service", "can_bus_can0/change_state"),
      name("set_boards_service", "can_bus_can0/set_boards"));
    std::vector<std::string> names;
    for (const auto & board : monitor_->boards()) {
      names.push_back(board.spec.name);
    }
    controller_ = std::make_unique<Controller>(
      control, names, *links_, [this](const std::string & text) {
        RCLCPP_INFO(get_logger(), "%s", text.c_str());
        log_row("command", "", "", nullptr, nullptr, text);
      });

    open_log();

    health_ = create_publisher<CanHealth>(
      name("health_topic", "can/can0/health"), rclcpp::QoS(1).reliable().transient_local());
    const auto diagnostics_topic = name("diagnostics_topic", "diagnostics");
    diagnostics_ = create_publisher<DiagnosticArray>(diagnostics_topic, rclcpp::QoS(10));
    listen_ = create_subscription<DiagnosticArray>(
      diagnostics_topic, rclcpp::QoS(50),
      [this](DiagnosticArray::ConstSharedPtr msg) {on_diagnostics(*msg);});
    control_ = create_service<CanControl>(
      name("control_service", "can/can0/control"),
      [this](
        std::shared_ptr<rclcpp::Service<CanControl>> service,
        std::shared_ptr<rmw_request_id_t> header, std::shared_ptr<CanControl::Request> request) {
        on_control(service, header, *request);
      });
    reset_ = create_service<Trigger>(
      name("reset_service", "can/can0/health/reset"),
      [this](Trigger::Request::ConstSharedPtr, Trigger::Response::SharedPtr response) {
        monitor_->reset_counts();
        log_row("command", "", "", nullptr, nullptr, "counters reset");
        response->success = true;
        response->message = "counters reset";
      });

    poll_timer_ = create_wall_timer(period(poll), [this]() {poll_bus();});
    publish_timer_ = create_wall_timer(period(1.0 / publish_rate), [this]() {publish();});
    rate_timer_ = create_wall_timer(period(rate_period), [this]() {roll();});
    RCLCPP_INFO(
      get_logger(), "listening on %s for %zu boards%s%s", socket_.channel.c_str(), names.size(),
      log_ ? ", log " : "", log_ ? log_->path().c_str() : "");
  }

  ~CanManagerNode() override
  {
    if (log_) {
      log_->flush();
    }
  }

private:
  template<typename T>
  T declare(const std::string & parameter, const T & fallback, const std::string & description)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    descriptor.read_only = true;
    try {
      return declare_parameter<T>(parameter, fallback, descriptor);
    } catch (const std::exception & error) {
      throw std::invalid_argument(parameter + ": " + error.what());
    }
  }

  std::string name(const std::string & parameter, const std::string & fallback)
  {
    return declare(parameter, fallback, "name of a topic or service");
  }

  double positive(const std::string & parameter, double fallback, const std::string & description)
  {
    const double value = declare(parameter, fallback, description);
    if (!(std::isfinite(value) && value > 0.0 && value <= 1e6)) {
      throw std::invalid_argument(parameter + ": must be above zero (and at most 1e6)");
    }
    return value;
  }

  std::vector<BoardSpec> declare_boards()
  {
    const std::vector<std::string> none;
    const BoardSpec defaults;
    const double timeout = declare(
      "heartbeat_timeout", defaults.heartbeat_timeout, "s without a heartbeat: unhealthy");
    const double silent = declare(
      "silent_after", defaults.silent_after, "s without a frame: lost");

    std::map<std::string, BoardSpec> classes;
    for (const auto & board_class : declare("classes", none, "classes of boards")) {
      const std::string key = "class." + board_class;
      BoardSpec & spec = classes[board_class];
      for (const bool sent : {false, true}) {
        const std::string side = sent ? ".tx" : ".rx";
        for (const auto & message : declare(key + side, none, "messages of the class")) {
          FrameType type;
          type.name = message;
          type.sent = sent;
          const std::string prefix = key + ".message." + message;
          type.type = declare(prefix + ".type", type.type, "message type");
          type.length = declare(prefix + ".length", type.length, "bytes");
          spec.types.push_back(type);
        }
      }
      spec.heartbeat = declare(key + ".heartbeat", std::string(), "received heartbeat");
      spec.heartbeat_request = declare(
        key + ".heartbeat_request", std::string(), "sent message the heartbeat answers");
    }

    std::vector<BoardSpec> boards;
    for (const auto & device : declare("devices", none, "boards on the bus")) {
      const std::string key = "device." + device;
      const auto board_class = declare(key + ".class", std::string(), "one of classes");
      const auto found = classes.find(board_class);
      if (found == classes.end()) {
        throw std::invalid_argument(key + ".class: '" + board_class + "' is not in classes");
      }
      // the class gives the board its messages, the board may change any of them
      BoardSpec spec = found->second;
      for (auto & type : spec.types) {
        const std::string prefix = key + ".message." + type.name;
        type.type = declare(prefix + ".type", type.type, "message type, this board");
        type.length = declare(prefix + ".length", type.length, "bytes, this board");
      }
      spec.heartbeat = declare(key + ".heartbeat", spec.heartbeat, "empty: none, this board");
      spec.heartbeat_request = declare(
        key + ".heartbeat_request", spec.heartbeat_request, "empty: none, this board");
      spec.name = device;
      spec.node_id = declare(key + ".node_id", spec.node_id, "board on the bus");
      spec.heartbeat_timeout = declare(key + ".heartbeat_timeout", timeout, "s, this board");
      spec.silent_after = declare(key + ".silent_after", silent, "s, this board");
      boards.push_back(spec);
    }
    return boards;
  }

  void open_log()
  {
    const auto folder = declare("log_dir", std::string("~/.ros/can_log"), "empty: no log file");
    const auto bytes = declare("log_max_bytes", int64_t{5000000}, "size of one log file");
    const auto files = declare("log_files", int64_t{5}, "log files kept");
    if (!folder.empty()) {
      log_ = std::make_unique<CsvLog>(
        folder, "can_manager",
        std::vector<std::string>{
          "time", "event", "board", "state", "rx_frames", "rx_bytes", "tx_frames", "tx_bytes",
          "detail"},
        bytes, files);
    }
  }

  void log_row(
    const std::string & event, const std::string & board, const std::string & state,
    const Tally * rx, const Tally * tx, const std::string & detail)
  {
    if (!log_) {
      return;
    }
    const auto count = [](const Tally * tally, bool bytes) {
        return tally ? std::to_string(bytes ? tally->recent_bytes : tally->recent_frames) : "";
      };
    if (!log_->write(
        {utc_text(system_ns()), event, board, state, count(rx, false), count(rx, true),
          count(tx, false), count(tx, true), detail}))
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), kWarnPeriodMs, "log: %s", log_->error().c_str());
    }
  }

  void read_bus(double time)
  {
    if (!bus_) {
      if (time < next_open_) {
        return;
      }
      next_open_ = time + reconnect_period_;
      std::string why;
      bus_ = open_socket_can(socket_, why);  // receives only, nothing here calls send()
      if (!bus_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kWarnPeriodMs, "%s", why.c_str());
        return;
      }
      RCLCPP_INFO(get_logger(), "%s is open", socket_.channel.c_str());
    }
    for (int i = 0; i < kBatchesPerPoll; ++i) {
      frames_.clear();
      if (!bus_->receive(frames_, kReadBatch, 0)) {
        RCLCPP_WARN(get_logger(), "%s is lost", socket_.channel.c_str());
        bus_.reset();
        next_open_ = time + reconnect_period_;
        return;
      }
      const int64_t wall = system_ns();
      for (const Frame & frame : frames_) {
        const double waited = std::clamp((wall - frame.stamp_ns) * 1e-9, 0.0, kOldestFrame);
        monitor_->frame(frame, steady_now() - waited);
      }
      if (frames_.size() < static_cast<std::size_t>(kReadBatch)) {
        return;
      }
    }
  }

  bool driver_alive(double time) const
  {
    return driver_heard_ >= 0.0 && time - driver_heard_ <= driver_timeout_;
  }

  void poll_bus()
  {
    read_bus(steady_now());
    const double time = steady_now();
    if (!driver_alive(time)) {
      controller_->driver_gone();
    }
    controller_->tick(time);
    judge(time);
  }

  void judge(double time)
  {
    for (std::size_t i = 0; i < monitor_->boards().size(); ++i) {
      monitor_->set_stopped(i, controller_->is_stopped(monitor_->boards()[i].spec.name));
    }
    const auto changes = monitor_->evaluate(time);
    for (const auto & change : changes) {
      const std::string & board = monitor_->boards()[change.board].spec.name;
      since_[change.board] = now();
      const std::string text = board + ": " + health_name(change.from) + " -> " +
        health_name(change.to) + " (" + change.reason + ")";
      if (change.to == Health::kUnhealthy || change.to == Health::kLost) {
        RCLCPP_WARN(get_logger(), "%s", text.c_str());
      } else {
        RCLCPP_INFO(get_logger(), "%s", text.c_str());
      }
      log_row("health", board, health_name(change.to), nullptr, nullptr, change.reason);
    }
    if (!changes.empty()) {
      if (log_) {
        log_->flush();
      }
      publish();
    }
  }

  void roll()
  {
    monitor_->roll(steady_now());
    for (const auto & board : monitor_->boards()) {
      log_row("counts", board.spec.name, health_name(board.health), &board.rx, &board.tx, "");
    }
    if (log_) {
      log_->flush();
    }
  }

  void on_diagnostics(const DiagnosticArray & array)
  {
    const double time = steady_now();
    const std::string own = std::string(get_name()) + ": ";
    for (const auto & status : array.status) {
      if (status.name.rfind(own, 0) == 0) {
        continue;
      }
      if (status.name.rfind(driver_node_ + ": ", 0) == 0) {
        on_driver(status, rclcpp::Time(array.header.stamp, RCL_ROS_TIME), time);
      } else if (monitor_->index_of(status.hardware_id) >= 0) {
        // two nodes report a board, its sensor and its actuator side: the newest of each is kept
        decoders_[status.hardware_id][status.name] = {status.message, status.level, time};
      }
    }
  }

  void on_driver(const DiagnosticStatus & status, const rclcpp::Time & stamp, double time)
  {
    driver_heard_ = time;
    driver_status_ = status.message;
    std::map<std::string, std::string> values;
    for (const auto & item : status.values) {
      values[item.key] = item.value;
    }
    driver_bus_off_ = values["bus_off"] == "true";
    driver_dropped_ = to_count(values["kernel_dropped"]);
    driver_replaced_ = to_count(values["replaced"]);
    driver_send_failed_ = to_count(values["send_failed"]);
    driver_refused_ = to_count(values["refused"]);
    adapter_lost_ = to_count(values["adapter_lost"]);
    if (stamp <= links_->changed()) {
      return;  // written before the last change took effect
    }
    // only a running driver says whether it is connected, one that failed reports an error
    controller_->report_stack(
      values.count("connected") == 0 && status.level != DiagnosticStatus::ERROR);
    if (values.count("stopped") != 0) {
      controller_->report_gate(split_names(values["stopped"]));
    }
  }

  std::string bus_state() const
  {
    if (!bus_) {
      return "not connected";
    }
    if (bus_->bus_off() || (driver_alive(steady_now()) && driver_bus_off_)) {
      return "bus off";
    }
    const int level = bus_->error_level();
    return level == 2 ? "error passive" : level == 1 ? "error warning" : "ok";
  }

  CanHealth message() const
  {
    const double time = steady_now();
    const auto age = [time](double last) {
        return static_cast<float>(last < 0.0 ? -1.0 : time - last);
      };
    CanHealth out;
    out.header.stamp = now();
    out.connected = static_cast<bool>(bus_);
    out.bus_state = bus_state();
    const BusCounts & bus = monitor_->bus();
    out.bus_load = static_cast<float>(bus.load);
    out.frames = bus.frames;
    out.bytes = bus.bytes;
    out.unknown_ids = bus.unknown_ids;
    out.unknown_can_ids.assign(bus.unknown_can_ids.begin(), bus.unknown_can_ids.end());
    if (bus_) {
      out.other_frames = bus_->other_frames();
      out.error_frames = bus_->error_frames();
      out.kernel_dropped = bus_->dropped();
    }
    out.driver_alive = driver_alive(time);
    out.driver_status = out.driver_alive ? driver_status_ : "no diagnostics from the driver";
    out.driver_kernel_dropped = driver_dropped_;
    out.driver_send_failed = driver_send_failed_;
    out.driver_refused = driver_refused_;
    out.adapter_lost = adapter_lost_;
    for (std::size_t i = 0; i < monitor_->boards().size(); ++i) {
      const BoardState & board = monitor_->boards()[i];
      BoardHealth item;
      item.name = board.spec.name;
      item.node_id = static_cast<uint8_t>(board.spec.node_id);
      item.state = static_cast<uint8_t>(board.health);
      item.reason = board.reason;
      item.since = since_[i];
      item.rx_frames = board.rx.frames;
      item.rx_bytes = board.rx.bytes;
      item.tx_frames = board.tx.frames;
      item.tx_bytes = board.tx.bytes;
      item.rx_rate = static_cast<float>(board.rx.rate);
      item.tx_rate = static_cast<float>(board.tx.rate);
      item.last_age = age(board.rx.last);
      item.longest_gap = static_cast<float>(board.rx.longest_gap);
      item.heartbeat_delay = static_cast<float>(board.heartbeat_delay);
      item.wrong_heartbeats = board.wrong_heartbeats;
      item.unknown_types = board.unknown_types;
      item.wrong_lengths = board.wrong_lengths;
      for (const auto & [type, tally] : board.types) {
        rover_msgs::msg::CanTypeStats stats;
        stats.name = type.name;
        stats.type = static_cast<uint8_t>(type.type);
        stats.sent = type.sent;
        stats.frames = tally.frames;
        stats.bytes = tally.bytes;
        stats.rate = static_cast<float>(tally.rate);
        stats.last_age = age(tally.last);
        stats.longest_gap = static_cast<float>(tally.longest_gap);
        item.types.push_back(stats);
      }
      item.decoder = decoder_text(board.spec.name, time);
      out.boards.push_back(item);
    }
    return out;
  }

  // What the board's nodes say, worst level first: "<node>: <board>: <message>", joined with "; ".
  std::string decoder_text(const std::string & board, double time) const
  {
    const auto found = decoders_.find(board);
    if (found == decoders_.end()) {
      return "";
    }
    std::multimap<int, std::string, std::greater<int>> worst;  // equal levels stay in name order
    for (const auto & [name, said] : found->second) {
      if (time - said.time <= driver_timeout_) {
        worst.emplace(said.level, name + ": " + said.message);
      }
    }
    std::string text;
    for (const auto & [level, line] : worst) {
      text += (text.empty() ? "" : "; ") + line;
    }
    return text;
  }

  std::string bus_line(const CanHealth & health) const
  {
    char text[512];
    std::snprintf(
      text, sizeof(text),
      "bus %s: %s, load %.1f %%, frames %" PRIu64 ", unknown ids %" PRIu64 ", "
      "error frames %" PRIu64 "; driver: %s, "
      "kernel drops %" PRIu64 ", send failures %" PRIu64 ", refused %" PRIu64,
      socket_.channel.c_str(), health.bus_state.c_str(), 100.0 * health.bus_load,
      static_cast<uint64_t>(health.frames),
      static_cast<uint64_t>(health.unknown_ids),
      static_cast<uint64_t>(health.error_frames), health.driver_status.c_str(),
      static_cast<uint64_t>(health.driver_kernel_dropped),
      static_cast<uint64_t>(health.driver_send_failed),
      static_cast<uint64_t>(health.driver_refused));
    return text;
  }

  void publish()
  {
    const CanHealth health = message();
    health_->publish(health);

    DiagnosticArray array;
    array.header.stamp = health.header.stamp;
    const auto add = [](DiagnosticStatus & status, const std::string & key,
      const std::string & value) {
        diagnostic_msgs::msg::KeyValue item;
        item.key = key;
        item.value = value;
        status.values.push_back(item);
      };
    DiagnosticStatus bus;
    bus.name = std::string(get_name()) + ": bus";
    bus.hardware_id = socket_.channel;
    bus.level = !health.connected || health.bus_state == "bus off" || !health.driver_alive ?
      DiagnosticStatus::ERROR :
      health.bus_state != "ok" ? DiagnosticStatus::WARN : DiagnosticStatus::OK;
    bus.message = !health.connected || health.bus_state != "ok" ? health.bus_state :
      !health.driver_alive ? health.driver_status : "ok";
    add(bus, "load", number(health.bus_load));
    add(bus, "frames", std::to_string(health.frames));
    add(bus, "unknown_ids", std::to_string(health.unknown_ids));
    add(bus, "error_frames", std::to_string(health.error_frames));
    add(bus, "kernel_dropped", std::to_string(health.kernel_dropped));
    // latest wins, the driver's count
    add(bus, "driver_replaced", std::to_string(driver_replaced_));
    array.status.push_back(bus);
    for (const auto & board : health.boards) {
      DiagnosticStatus status;
      status.name = std::string(get_name()) + ": " + board.name;
      status.hardware_id = board.name;
      status.level = board.state == BoardHealth::LOST || board.state == BoardHealth::UNHEALTHY ?
        DiagnosticStatus::ERROR :
        board.state == BoardHealth::HEALTHY || board.state == BoardHealth::STOPPED ?
        DiagnosticStatus::OK : DiagnosticStatus::WARN;
      status.message = std::string(health_name(static_cast<Health>(board.state))) + ": " +
        board.reason;
      add(status, "rx_rate", number(board.rx_rate));
      add(status, "tx_rate", number(board.tx_rate));
      add(status, "last_age", number(board.last_age));
      add(status, "longest_gap", number(board.longest_gap));
      add(status, "heartbeat_delay", number(board.heartbeat_delay));
      add(status, "wrong_heartbeats", std::to_string(board.wrong_heartbeats));
      add(status, "unknown_types", std::to_string(board.unknown_types));
      add(status, "wrong_lengths", std::to_string(board.wrong_lengths));
      array.status.push_back(status);
    }
    diagnostics_->publish(array);
  }

  void on_control(
    std::shared_ptr<rclcpp::Service<CanControl>> service,
    std::shared_ptr<rmw_request_id_t> header, const CanControl::Request & request)
  {
    const auto reply = [service, header](bool success, const std::string & text) {
        CanControl::Response response;
        response.success = success;
        response.message = text;
        service->send_response(*header, response);
      };
    if (request.action == "status") {
      const std::string wrong = controller_->unknown(request.boards);
      reply(
        wrong.empty(), !wrong.empty() ? wrong :
        bus_line(message()) + "\n" + board_lines(*monitor_, request.boards, steady_now()));
      return;
    }
    const std::string asked = request.action + " " +
      (request.boards.empty() ? "all" : join_names(request.boards));
    log_row("command", "", "", nullptr, nullptr, asked);
    controller_->command(
      request.action, request.boards, steady_now(),
      [this, reply, asked](bool success, const std::string & text) {
        if (success) {
          RCLCPP_INFO(get_logger(), "%s", text.c_str());
        } else {
          RCLCPP_WARN(get_logger(), "%s", text.c_str());
        }
        log_row("command", "", success ? "done" : "failed", nullptr, nullptr, asked + ": " + text);
        if (log_) {
          log_->flush();
        }
        judge(steady_now());  // health shows the result before the caller hears of it
        reply(success, text);
      });
  }

  SocketOptions socket_;
  std::unique_ptr<Bus> bus_;
  std::vector<Frame> frames_;
  double reconnect_period_ = 0.5;
  double next_open_ = 0.0;

  std::unique_ptr<BusMonitor> monitor_;
  std::vector<rclcpp::Time> since_;  // of each board's health
  std::unique_ptr<RosLinks> links_;
  std::unique_ptr<Controller> controller_;
  std::unique_ptr<CsvLog> log_;

  std::string driver_node_;
  double driver_timeout_ = 2.0;
  double driver_heard_ = -1.0;
  std::string driver_status_;
  bool driver_bus_off_ = false;
  uint64_t driver_dropped_ = 0;
  uint64_t driver_replaced_ = 0;
  uint64_t driver_send_failed_ = 0;
  uint64_t driver_refused_ = 0;
  uint64_t adapter_lost_ = 0;
  struct Said
  {
    std::string message;
    int level = 0;
    double time = 0.0;
  };
  std::map<std::string, std::map<std::string, Said>> decoders_;  // board -> status name

  rclcpp::Publisher<CanHealth>::SharedPtr health_;
  rclcpp::Publisher<DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::Subscription<DiagnosticArray>::SharedPtr listen_;
  rclcpp::Service<CanControl>::SharedPtr control_;
  rclcpp::Service<Trigger>::SharedPtr reset_;
  rclcpp::TimerBase::SharedPtr poll_timer_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
  rclcpp::TimerBase::SharedPtr rate_timer_;
};

}  // namespace rover_can

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    rclcpp::spin(std::make_shared<rover_can::CanManagerNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("can_manager"), "bad parameter %s", error.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
