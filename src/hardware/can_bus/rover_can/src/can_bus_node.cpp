// The CAN bus as a lifecycle component. Configure reads the parameters, activate opens the bus,
// deactivate, shutdown and exit send the safe frames before the bus closes. The service
// can_bus_can0/set_boards stops and starts single boards, the choice holds while the process runs.
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rover_can/bus.hpp"
#include "rover_can/config.hpp"
#include "rover_can/cpu_affinity.hpp"
#include "rover_can/codec/codec.hpp"
#include "rover_can/driver.hpp"
#include "rover_can/heartbeats.hpp"
#include "rover_msgs/msg/can_frame.hpp"
#include "rover_msgs/srv/can_boards.hpp"

namespace rover_can
{

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
using CanBoards = rover_msgs::srv::CanBoards;
using CanFrame = rover_msgs::msg::CanFrame;
using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
using State = rclcpp_lifecycle::State;

namespace
{

constexpr int kWarnPeriodMs = 1000;
// How often the heartbeats are looked at. A heartbeat is sent at most this late, which is little
// against the periods of 0.1 s and more of the boards.
constexpr int kHeartbeatTickMs = 10;

// class.<class>.heartbeat.*: how the heartbeat of the boards of a class is built. An empty message
// means the class has none.
struct HeartbeatClass
{
  std::string message;
  double period = 0.0;
  int64_t value_max = 0;
  int64_t first_offset = 0;
  std::string first_type = "uint8";
  int64_t second_offset = 1;
  std::string second_type = "uint8";
  int64_t while_type = -1;  // -1: always
  double while_timeout = 0.0;
};

int64_t steady_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

int64_t to_ns(double seconds) {return static_cast<int64_t>(seconds * 1e9);}

}  // namespace

class CanBusNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit CanBusNode(const rclcpp::NodeOptions & options)
  : rclcpp_lifecycle::LifecycleNode("can_bus_can0", options)
  {
    declare_parameters();
    // in any state: a choice made while not active applies at the next activation
    set_boards_ = create_service<CanBoards>(
      set_boards_service_,
      [this](CanBoards::Request::ConstSharedPtr request, CanBoards::Response::SharedPtr response) {
        set_boards(*request, *response);
      });

    // here and not in configure: a node that is not configured or not active reports too, so this
    // is not a lifecycle publisher either
    diagnostics_ =
      rclcpp::create_publisher<DiagnosticArray>(*this, diagnostics_topic_, rclcpp::QoS(10));
    double rate = settings_.diagnostics_rate;
    if (!(rate > 0.0 && rate <= 1e6)) {
      rate = Settings{}.diagnostics_rate;  // configure refuses it, report that at the default rate
    }
    diagnostics_timer_ = create_wall_timer(
      std::chrono::nanoseconds(to_ns(1.0 / rate)), [this]() {report();});

    // SIGINT and SIGTERM shut the context down: the safe frames go out before anything else ends.
    shutdown_handle_ = get_node_base_interface()->get_context()->add_pre_shutdown_callback(
      [this]() {
        std::lock_guard<std::mutex> lock(mutex_);
        exiting_ = true;
        driver_.reset();
      });

    if (autostart_) {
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
  struct Board
  {
    std::string name;
    uint8_t node_id = 0;
    rclcpp::Subscription<CanFrame>::SharedPtr subscription;  // its tx topic
    // not a lifecycle publisher: rclcpp_lifecycle keeps those for good, one more at every
    // configure. Only the driver publishes on it, and the driver runs only while the node is
    // active.
    rclcpp::Publisher<CanFrame>::SharedPtr publisher;
    std::atomic<uint64_t> count{0};   // frames, written by the receive thread
    std::atomic<int64_t> last_ns{0};  // steady time of the newest frame
    uint64_t reported = 0;            // count at the last diagnostics
  };

  template<typename T>
  T declare(const std::string & name, const T & fallback, const std::string & description)
  {
    // a wrong type throws: kept for configure, so that the node still loads and can say why
    try {
      if (has_parameter(name)) {  // a name listed twice, reported by configure
        return get_parameter(name).get_value<T>();
      }
      rcl_interfaces::msg::ParameterDescriptor descriptor;
      descriptor.description = description;
      descriptor.read_only = true;
      return declare_parameter<T>(name, fallback, descriptor);
    } catch (const std::exception & error) {
      const std::string what = name + ": " + error.what();
      RCLCPP_ERROR(get_logger(), "bad parameter %s", what.c_str());
      if (parameter_error_.empty()) {
        parameter_error_ = what;
      }
      return fallback;
    }
  }

  void declare_parameters()
  {
    Settings & s = settings_;
    autostart_ = declare("autostart", autostart_, "configure and activate at start");
    s.channel = declare("channel", s.channel, "CAN interface");
    s.bitrate = declare("bitrate", s.bitrate, "bit/s, set by setup_can.sh");
    s.restart_ms = declare("restart_ms", s.restart_ms, "ms after bus-off, set by setup_can.sh");
    s.txqueuelen = declare("txqueuelen", s.txqueuelen, "frames, set by setup_can.sh");
    s.irq_priority = declare("irq_priority", s.irq_priority, "SCHED_FIFO, set by setup_can.sh");
    s.id_shift = declare("id_shift", s.id_shift, "bus id = node << id_shift | type");
    s.command_timeout = declare("command_timeout", s.command_timeout, "s, then the safe frame");
    s.reconnect_period = declare("reconnect_period", s.reconnect_period, "s between reopens");
    s.rx_priority = declare("rx_priority", s.rx_priority, "SCHED_FIFO, 0 is normal");
    s.tx_priority = declare("tx_priority", s.tx_priority, "SCHED_FIFO, 0 is normal");
    s.rx_cpus = declare("rx_cpus", s.rx_cpus, "cpus of the receive thread, empty: not pinned");
    s.tx_cpus = declare("tx_cpus", s.tx_cpus, "cpus of the send thread, empty: not pinned");
    s.rx_buffer = declare("rx_buffer", s.rx_buffer, "bytes of socket receive buffer");
    s.rx_batch = declare("rx_batch", s.rx_batch, "most frames taken in one read");
    s.rx_timing = declare("rx_timing", s.rx_timing, "time the receive thread, diagnostics rx.*");
    s.rx_depth = declare("rx_depth", s.rx_depth, "history of each rx topic");
    s.tx_depth = declare("tx_depth", s.tx_depth, "default history of each tx topic");
    s.rx_topic = declare("rx_topic", s.rx_topic, "topic of a board's frames, {device} is its name");
    s.tx_topic = declare("tx_topic", s.tx_topic,
        "topic of frames for a board, {device} is its name");
    set_boards_service_ =
      declare("set_boards_service", set_boards_service_, "service that stops and starts boards");
    diagnostics_topic_ = declare("diagnostics_topic", diagnostics_topic_, "topic of diagnostics");
    s.event_queue = declare("event_queue", s.event_queue, "one-off frames that may wait");
    s.silent_after = declare("silent_after", s.silent_after, "s without a frame: silent");
    s.diagnostics_rate = declare("diagnostics_rate", s.diagnostics_rate, "Hz");

    const std::vector<std::string> none;
    for (const auto & name : declare("devices", none, "boards on the bus")) {
      DeviceSpec device;
      device.name = name;
      const std::string key = "device." + name;
      device.node_id = declare(key + ".node_id", device.node_id, "board on the bus");
      device.board_class = declare(key + ".class", device.board_class, "one of classes");
      device.tx_depth = declare(key + ".tx_depth", s.tx_depth, "history of its tx topic");
      devices_.push_back(device);
    }
    const auto at_start = declare(
      "start_boards", none, "boards running from the start, the others are stopped, empty: all");
    if (!at_start.empty()) {
      const std::set<std::string> wanted(at_start.begin(), at_start.end());
      unknown_at_start_ = unknown_boards(at_start);
      for (const DeviceSpec & device : devices_) {
        if (wanted.count(device.name) == 0) {
          stopped_.insert(device.name);
        }
      }
    }
    for (const auto & name : declare("classes", none, "classes of boards")) {
      ClassSpec board_class;
      board_class.name = name;
      const std::string key = "class." + name;
      declare_heartbeat(key + ".heartbeat", name);
      for (const auto & message : declare(key + ".tx", none, "what may be sent")) {
        MessageSpec spec;
        spec.name = message;
        const std::string prefix = key + "." + message;
        spec.type = declare(prefix + ".type", spec.type, "message type");
        spec.kind = declare(prefix + ".kind", spec.kind, "command, event or stop");
        spec.length = declare(prefix + ".length", spec.length, "bytes");
        spec.safe = declare(prefix + ".safe", spec.safe, "bytes sent on silence and exit");
        spec.at_start = declare(prefix + ".at_start", spec.at_start, "also before any command");
        spec.cancels = declare(prefix + ".cancels", spec.cancels, "safe frames this one stops");
        board_class.tx.push_back(spec);
      }
      classes_.push_back(board_class);
    }
  }

  void declare_heartbeat(const std::string & key, const std::string & class_name)
  {
    HeartbeatClass beat;
    beat.message = declare(key + ".message", beat.message, "tx frame that is the heartbeat");
    if (beat.message.empty()) {
      return;
    }
    beat.period = declare(key + ".period", beat.period, "s between heartbeats");
    beat.value_max = declare(key + ".value_max", beat.value_max, "the numbers are 0 to this");
    beat.first_offset = declare(key + ".first.offset", beat.first_offset, "byte of the first");
    beat.first_type = declare(key + ".first.type", beat.first_type, "its type");
    beat.second_offset = declare(key + ".second.offset", beat.second_offset, "byte of the second");
    beat.second_type = declare(key + ".second.type", beat.second_type, "its type");
    beat.while_type = declare(
      key + ".while_type", beat.while_type, "rx type that has to be heard, -1: always");
    beat.while_timeout = declare(
      key + ".while_timeout", beat.while_timeout, "s that type may be silent");
    heartbeat_classes_[class_name] = beat;
  }

  // The heartbeats of the boards whose class has one.
  Heartbeats build_heartbeats() const
  {
    std::vector<HeartbeatSpec> specs;
    std::random_device random;
    for (std::size_t i = 0; i < devices_.size(); ++i) {
      const auto found = heartbeat_classes_.find(devices_[i].board_class);
      if (found == heartbeat_classes_.end()) {
        continue;
      }
      const std::string key = "class." + devices_[i].board_class + ".heartbeat";
      const HeartbeatClass & beat = found->second;
      const MessageSpec * message = nullptr;
      for (const ClassSpec & board_class : classes_) {
        for (const MessageSpec & spec : board_class.tx) {
          if (board_class.name == devices_[i].board_class && spec.name == beat.message) {
            message = &spec;
          }
        }
      }
      if (message == nullptr) {
        throw std::invalid_argument(key + ".message: " + beat.message + " is not a tx message");
      }
      const auto field = [&key](int64_t offset, const std::string & type, const char * which) {
          const auto kind = codec::type_from_name(type);
          if (!kind) {
            throw std::invalid_argument(key + "." + which + ".type: unknown type " + type);
          }
          codec::Field out;
          out.offset = static_cast<int>(offset);
          out.type = *kind;
          return out;
        };
      HeartbeatSpec spec;
      spec.node_id = static_cast<uint8_t>(map_->node_ids()[i]);
      spec.type = static_cast<uint8_t>(message->type);
      spec.length = static_cast<uint8_t>(message->length);
      spec.first = field(beat.first_offset, beat.first_type, "first");
      spec.second = field(beat.second_offset, beat.second_type, "second");
      spec.period = beat.period;
      spec.value_max = beat.value_max;
      spec.while_type = beat.while_type;
      spec.while_timeout = beat.while_timeout;
      spec.seed = random();  // each board its own numbers
      specs.push_back(spec);
    }
    return Heartbeats(specs, static_cast<int>(settings_.id_shift));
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
      }  // else: the board is stopped or the bus is lost, refused and counted by the driver
    }
  }

  void configure_bus()
  {
    if (!parameter_error_.empty()) {
      throw std::invalid_argument(parameter_error_);
    }
    check_settings(settings_);
    if (!unknown_at_start_.empty()) {
      throw std::invalid_argument("start_boards: unknown board " + unknown_at_start_);
    }
    map_.emplace(settings_.id_shift, classes_, devices_);

    auto heartbeats = std::make_unique<Heartbeats>(build_heartbeats());
    if (!heartbeats->empty()) {
      heartbeat_timer_ = create_wall_timer(
        std::chrono::milliseconds(kHeartbeatTickMs), [this]() {send_heartbeats();});
    }
    heartbeats_ = std::move(heartbeats);

    const auto rx_qos = rclcpp::QoS(rclcpp::KeepLast(settings_.rx_depth)).reliable();
    by_node_.fill(nullptr);
    for (std::size_t i = 0; i < devices_.size(); ++i) {
      auto board = std::make_unique<Board>();
      board->name = devices_[i].name;
      board->node_id = map_->node_ids()[i];
      board->publisher = rclcpp::create_publisher<CanFrame>(
        *this, topic_of(settings_.rx_topic, board->name), rx_qos);
      Board * raw = board.get();
      board->subscription = create_subscription<CanFrame>(
        topic_of(settings_.tx_topic, board->name),
        rclcpp::QoS(rclcpp::KeepLast(devices_[i].tx_depth)).reliable(),
        [this, raw](CanFrame::ConstSharedPtr msg) {on_tx(*raw, *msg);});
      by_node_[board->node_id] = raw;
      boards_.push_back(std::move(board));
    }
  }

  // Call with mutex_ held.
  void start_driver()
  {
    DriverOptions options;
    options.command_timeout_ns = to_ns(settings_.command_timeout);
    options.reconnect_ns = to_ns(settings_.reconnect_period);
    options.event_queue = static_cast<std::size_t>(settings_.event_queue);
    options.rx_batch = static_cast<std::size_t>(settings_.rx_batch);
    options.rx_timing = settings_.rx_timing;
    options.rx_priority = static_cast<int>(settings_.rx_priority);
    options.tx_priority = static_cast<int>(settings_.tx_priority);
    options.rx_cpus = parse_cpu_list("rx_cpus", settings_.rx_cpus);
    options.tx_cpus = parse_cpu_list("tx_cpus", settings_.tx_cpus);
    options.id_shift = static_cast<int>(settings_.id_shift);
    options.board_silent_ns = to_ns(settings_.silent_after);  // a board heard again has restarted
    options.cancels = map_->cancels();

    SocketOptions socket;
    socket.channel = settings_.channel;
    socket.rx_buffer = static_cast<int>(settings_.rx_buffer);
    socket.node_ids = map_->node_ids();
    socket.id_shift = static_cast<int>(settings_.id_shift);

    started_ns_ = last_report_ns_ = steady_ns();
    for (auto & board : boards_) {
      board->count = 0;
      board->last_ns = 0;
      board->reported = 0;
    }
    refused_ = 0;
    heartbeats_sent_ = 0;
    previous_ = DriverStats{};
    previous_refused_ = 0;
    previous_adapter_lost_ = adapter_lost(settings_.channel);

    driver_ = std::make_unique<Driver>(
      options, map_->safe_rules(),
      [socket](std::string & why) {return open_socket_can(socket, why);},
      [this](const Frame & frame) {on_rx(frame);},
      [logger = get_logger()](const std::string & text) {
        RCLCPP_WARN(logger, "%s", text.c_str());
      });
    for (const auto & board : boards_) {
      driver_->set_board(board->node_id, stopped_.count(board->name) == 0);
    }
    driver_->start();
    RCLCPP_INFO(
      get_logger(), "running on %s with %zu boards", settings_.channel.c_str(), boards_.size());
  }

  void stop_driver()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    driver_.reset();  // stops it
  }

  void release()
  {
    stop_driver();
    by_node_.fill(nullptr);
    heartbeat_timer_.reset();
    heartbeats_.reset();
    boards_.clear();
    map_.reset();
  }

  // The driver's receive thread. Must not take mutex_: stopping the driver holds it and joins us.
  void on_rx(const Frame & frame)
  {
    const int shift = static_cast<int>(settings_.id_shift);
    Board * board = by_node_[id_node(frame.id, shift)];
    if (board == nullptr) {
      return;  // not one of our boards
    }
    const int64_t now_ns = steady_ns();
    board->count.fetch_add(1, std::memory_order_relaxed);
    board->last_ns.store(now_ns, std::memory_order_relaxed);
    if (heartbeats_) {
      heartbeats_->heard(board->node_id, id_type(frame.id, shift), now_ns);
    }

    auto msg = std::make_unique<CanFrame>();  // handed over, not copied, within one process
    msg->header.stamp = rclcpp::Time(frame.stamp_ns);
    msg->node_id = id_node(frame.id, shift);
    msg->type = id_type(frame.id, shift);
    msg->length = static_cast<uint8_t>(std::min<std::size_t>(frame.length, kMaxData));
    std::copy_n(frame.data.begin(), msg->length, msg->data.begin());
    board->publisher->publish(std::move(msg));
  }

  void on_tx(const Board & board, const CanFrame & msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!driver_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), kWarnPeriodMs,
        "not active, frame for %s dropped", board.name.c_str());
      return;
    }
    // the rule is looked up for this board only, so a board cannot send for another
    const TxRule * rule =
      msg.node_id == board.node_id ? map_->find(board.node_id, msg.type) : nullptr;
    if (rule == nullptr || msg.length != rule->length) {
      ++refused_;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), kWarnPeriodMs,
        "refused on the tx topic of %s, node %u type %u: %s",
        board.name.c_str(), msg.node_id, msg.type,
        msg.node_id != board.node_id ? "node_id is not this board's" :
        rule == nullptr ? "not in the class of this board" : "wrong length");
      return;
    }
    Frame frame;
    frame.id = make_id(msg.node_id, msg.type, static_cast<int>(settings_.id_shift));
    frame.length = rule->length;
    std::copy_n(msg.data.begin(), rule->length, frame.data.begin());
    // a stopped board refuses too, which the driver counts: not worth a warning
    if (!driver_->send(frame, rule->kind) && driver_->board_enabled(board.node_id)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), kWarnPeriodMs,
        "node %u type %u not taken, event queue full", msg.node_id, msg.type);
    }
  }

  static std::string joined(const std::vector<std::string> & names)
  {
    std::string out;
    for (const auto & name : names) {
      out += (out.empty() ? "" : ",") + name;
    }
    return out;
  }

  // Those of names that are no board of the parameter devices, comma separated.
  std::string unknown_boards(const std::vector<std::string> & names) const
  {
    std::vector<std::string> unknown;
    for (const auto & name : names) {
      if (std::none_of(
          devices_.begin(), devices_.end(),
          [&name](const DeviceSpec & device) {return device.name == name;}))
      {
        unknown.push_back(name);
      }
    }
    return joined(unknown);
  }

  // The stopped boards in the order of the devices, comma separated. Call with mutex_ held.
  std::string stopped_list() const
  {
    std::vector<std::string> names;
    for (const DeviceSpec & device : devices_) {
      if (stopped_.count(device.name) != 0) {
        names.push_back(device.name);
      }
    }
    return joined(names);
  }

  void set_boards(const CanBoards::Request & request, CanBoards::Response & response)
  {
    const std::string unknown = unknown_boards(request.boards);
    if (!unknown.empty()) {
      response.success = false;
      response.message = "unknown board: " + unknown + ", nothing changed";
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    const std::set<std::string> asked(request.boards.begin(), request.boards.end());
    for (const DeviceSpec & device : devices_) {
      if (!asked.empty() && asked.count(device.name) == 0) {
        continue;
      }
      const bool changed = request.enable ?
        stopped_.erase(device.name) > 0 : stopped_.insert(device.name).second;
      if (!changed) {
        continue;
      }
      RCLCPP_INFO(
        get_logger(), "board %s %s", device.name.c_str(), request.enable ? "started" : "stopped");
      for (auto & board : boards_) {
        if (board->name == device.name) {
          if (request.enable) {
            board->last_ns = steady_ns();  // silent_after counts from now
          }
          if (driver_) {
            driver_->set_board(board->node_id, request.enable);
          }
        }
      }
    }
    const std::string stopped = stopped_list();
    response.success = true;
    response.message = stopped.empty() ? "all boards running" : "stopped: " + stopped;
  }

  void report()
  {
    DiagnosticStatus status;
    status.name = std::string(get_name()) + ": " + settings_.channel;
    status.hardware_id = settings_.channel;
    const auto add = [&status](const std::string & key, const std::string & value) {
        diagnostic_msgs::msg::KeyValue item;
        item.key = key;
        item.value = value;
        status.values.push_back(item);
      };

    std::lock_guard<std::mutex> lock(mutex_);
    add("stopped", stopped_list());
    if (!driver_) {
      status.level = error_.empty() ? DiagnosticStatus::WARN : DiagnosticStatus::ERROR;
      status.message = !error_.empty() ? error_ : map_ ? "inactive" : "not configured";
    } else {
      const DriverStats stats = driver_->stats();
      const uint64_t lost = adapter_lost(settings_.channel);
      const int64_t now_ns = steady_ns();
      const double elapsed = std::max(1e-9, (now_ns - last_report_ns_) * 1e-9);
      const int64_t silent_ns = to_ns(settings_.silent_after);

      std::string silent;
      for (auto & board : boards_) {
        const uint64_t count = board->count.load(std::memory_order_relaxed);
        add("rate." + board->name, std::to_string((count - board->reported) / elapsed));
        board->reported = count;
        // a board never heard counts from the start
        const int64_t heard = std::max(board->last_ns.load(), started_ns_);
        if (stopped_.count(board->name) == 0 && now_ns - heard > silent_ns) {
          silent += (silent.empty() ? "" : ", ") + board->name;
        }
      }
      add("connected", stats.connected ? "true" : "false");
      add("bus_off", stats.bus_off ? "true" : "false");
      add("silent", silent);
      add("received", std::to_string(stats.received));
      add("sent", std::to_string(stats.sent));
      add("send_failed", std::to_string(stats.send_failed));
      add("refused", std::to_string(refused_));
      add("heartbeats_sent", std::to_string(heartbeats_sent_));
      add("events_refused", std::to_string(stats.events_refused));
      add("replaced", std::to_string(stats.replaced));  // latest wins: not a loss
      add("refused_stopped", std::to_string(stats.refused_stopped));
      add("ignored_stopped", std::to_string(stats.ignored_stopped));
      add("kernel_dropped", std::to_string(stats.kernel_dropped));
      add("adapter_lost", std::to_string(lost));
      add("error_frames", std::to_string(stats.error_frames));
      add("reconnects", std::to_string(stats.reconnects));
      add("callback_errors", std::to_string(stats.callback_errors));
      add("rx.cpus", cpu_list_text(stats.rx_cpus));
      add("tx.cpus", cpu_list_text(stats.tx_cpus));
      if (settings_.rx_timing) {
        const RxTiming & rx = stats.rx;
        add("rx.publish_us_p50", std::to_string(rx.on_frame_us_p50));
        add("rx.publish_us_p99", std::to_string(rx.on_frame_us_p99));
        add("rx.publish_us_p999", std::to_string(rx.on_frame_us_p999));
        add("rx.publish_us_max", std::to_string(rx.on_frame_us_max));
        add("rx.gap_us_p99", std::to_string(rx.gap_us_p99));
        add("rx.gap_us_max", std::to_string(rx.gap_us_max));
        add("rx.backlog_max", std::to_string(rx.backlog_max));
        add("rx.batch_full", std::to_string(rx.batch_full));
        add("rx.batches", std::to_string(rx.batches));
        add("rx.batch_p50", std::to_string(rx.batch_p50));
        add("rx.batch_p99", std::to_string(rx.batch_p99));
      }

      // losing data: any of these grew since the last report
      const bool losing = stats.send_failed > previous_.send_failed ||
        stats.events_refused > previous_.events_refused ||
        stats.kernel_dropped > previous_.kernel_dropped ||
        stats.callback_errors > previous_.callback_errors || lost > previous_adapter_lost_;

      if (!stats.connected || stats.bus_off) {
        status.level = DiagnosticStatus::ERROR;
        status.message = stats.bus_off ? "bus off" : "not connected";
      } else if (losing) {
        status.level = DiagnosticStatus::WARN;
        status.message = "losing frames";
      } else if (stats.error_frames > previous_.error_frames) {
        status.level = DiagnosticStatus::WARN;
        status.message = "bus errors";
      } else if (refused_ > previous_refused_) {
        status.level = DiagnosticStatus::WARN;
        status.message = "refusing frames on the tx topics";
      } else if (!silent.empty()) {
        status.level = DiagnosticStatus::WARN;
        status.message = "silent: " + silent;
      } else {
        status.level = DiagnosticStatus::OK;
        status.message = "ok";
      }
      previous_ = stats;
      previous_refused_ = refused_;
      previous_adapter_lost_ = lost;
      last_report_ns_ = now_ns;
    }

    DiagnosticArray array;
    array.header.stamp = now();
    array.status.push_back(status);
    diagnostics_->publish(array);
  }

  Settings settings_;
  std::string set_boards_service_ = "can_bus_can0/set_boards";
  std::string diagnostics_topic_ = "diagnostics";
  bool autostart_ = false;
  std::string parameter_error_;  // a parameter that could not be read
  std::string error_;            // why configure or activate failed, for diagnostics
  std::vector<DeviceSpec> devices_;
  std::vector<ClassSpec> classes_;
  std::string unknown_at_start_;  // names of start_boards that are no board
  std::set<std::string> stopped_;  // with mutex_ held, once the node is built
  std::optional<BusMap> map_;
  std::map<std::string, HeartbeatClass> heartbeat_classes_;  // by class name

  // Fixed while a driver exists, so the receive thread reads them without a lock.
  std::vector<std::unique_ptr<Board>> boards_;
  std::array<Board *, 256> by_node_{};
  std::unique_ptr<Heartbeats> heartbeats_;  // heard() is the receive thread's, due() the timer's

  rclcpp::Service<CanBoards>::SharedPtr set_boards_;
  rclcpp::Publisher<DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
  rclcpp::TimerBase::SharedPtr autostart_timer_;
  rclcpp::PreShutdownCallbackHandle shutdown_handle_;

  std::mutex mutex_;  // driver_ and exiting_: the shutdown callback runs in another thread
  bool exiting_ = false;
  uint64_t refused_ = 0;  // unknown (node, type) or wrong length
  uint64_t heartbeats_sent_ = 0;  // taken by the driver
  uint64_t previous_refused_ = 0;
  uint64_t previous_adapter_lost_ = 0;
  DriverStats previous_;
  int64_t started_ns_ = 0;
  int64_t last_report_ns_ = 0;
  std::unique_ptr<Driver> driver_;  // last: ends first, while all it uses still exists
};

}  // namespace rover_can

RCLCPP_COMPONENTS_REGISTER_NODE(rover_can::CanBusNode)
