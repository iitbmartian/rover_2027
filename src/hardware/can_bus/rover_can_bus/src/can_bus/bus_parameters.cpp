#include "rover_can_bus/can_bus/bus_parameters.hpp"

#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace rover_can_bus
{

namespace
{

// The files of configs/can that hold the parameters, named when one is not set.
constexpr char kDriver[] = "driver.yaml";
constexpr char kBuses[] = "buses.yaml";
constexpr char kNames[] = "names.yaml";
constexpr char kNodes[] = "nodes.yaml";

std::string class_file(const std::string & class_name)
{
  return "classes/" + class_name + ".yaml";
}

}  // namespace

void BusParameters::keep_error(const std::string & what)
{
  RCLCPP_ERROR(node_.get_logger(), "bad parameter %s", what.c_str());
  if (parameter_error_.empty()) {
    parameter_error_ = what;
  }
}

BusParameters::BusParameters(rclcpp_lifecycle::LifecycleNode & node)
: node_(node), reader_(node.get_node_parameters_interface())
{
  declare_all();
}

void BusParameters::declare_all()
{
  declare_settings();
  declare_devices();
  declare_classes();
}

void BusParameters::reload()
{
  reader_.forget();
  settings_ = DriverSettings();
  parameter_error_.clear();
  devices_.clear();
  classes_.clear();
  unknown_at_start_.clear();
  stopped_at_start_.clear();
  try {
    declare_all();
  } catch (const std::exception & error) {
    parameter_error_ = error.what();
  }
}

bool BusParameters::update(const std::string & name, const rclcpp::ParameterValue & value)
{
  DriverSettings & s = settings_;
  const std::pair<const char *, double *> numbers[] = {
    {"command_timeout", &s.command_timeout}, {"reconnect_period", &s.reconnect_period},
    {"silent_after", &s.silent_after}, {"diagnostics_rate", &s.diagnostics_rate},
    {"retry_pause", &s.retry_pause}, {"retry_for", &s.retry_for},
    {"report_every", &s.report_every}, {"safe_retry_every", &s.safe_retry_every},
    {"receive_wait", &s.receive_wait}, {"link_wait", &s.link_wait},
    {"send_tick_min", &s.send_tick_min}, {"send_tick_max", &s.send_tick_max},
    {"warn_period", &s.warn_period},
    {"restart_delay", &s.restart_delay}, {"stats_rate", &s.stats_rate},
    {"trace.throttle", &s.trace_throttle}};
  for (const auto & number : numbers) {
    if (name == number.first) {
      *number.second = value.get<double>();
      return true;
    }
  }
  if (name == "rx_timing") {
    s.rx_timing = value.get<bool>();
    return true;
  }
  if (name == "trace.boards") {
    s.trace_boards = value.get<std::vector<std::string>>();
    return true;
  }
  if (name == "trace.direction") {
    s.trace_direction = value.get<std::string>();
    return true;
  }
  return false;
}

void BusParameters::declare_settings()
{
  DriverSettings & s = settings_;
  autostart_ = declare<bool>("autostart", "configure and activate at start", kDriver);
  s.channel = declare<std::string>("channel", "CAN interface", kBuses);
  s.bitrate = declare<int64_t>("bitrate", "bit/s, set by setup_can.sh", kBuses);
  s.restart_ms = declare<int64_t>("restart_ms", "ms after bus-off, set by setup_can.sh", kBuses);
  s.txqueuelen = declare<int64_t>("txqueuelen", "frames, set by setup_can.sh", kBuses);
  s.irq_priority = declare<int64_t>("irq_priority", "SCHED_FIFO, set by setup_can.sh", kDriver);
  s.id_shift = declare<int64_t>("id_shift", "bus id = node << id_shift | type", kBuses);
  s.command_timeout = declare<double>("command_timeout", "s, then the safe frame", kDriver);
  s.reconnect_period = declare<double>("reconnect_period", "s between reopens", kDriver);
  s.rx_priority = declare<int64_t>("rx_priority", "SCHED_FIFO, 0 is normal", kDriver);
  s.tx_priority = declare<int64_t>("tx_priority", "SCHED_FIFO, 0 is normal", kDriver);
  s.rx_cpus = declare_optional<std::vector<int64_t>>(
    "rx_cpus", "cpus of the receive thread, empty: not pinned").value_or(s.rx_cpus);
  s.tx_cpus = declare_optional<std::vector<int64_t>>(
    "tx_cpus", "cpus of the send thread, empty: not pinned").value_or(s.tx_cpus);
  s.rx_buffer = declare<int64_t>("rx_buffer", "bytes of socket receive buffer", kDriver);
  s.rx_batch = declare<int64_t>("rx_batch", "most frames taken in one read", kDriver);
  s.rx_timing = declare<bool>("rx_timing", "time the receive thread, diagnostics rx.*", kDriver);
  s.rx_depth = declare<int64_t>("rx_depth", "history of each rx topic", kDriver);
  s.tx_depth = declare<int64_t>("tx_depth", "default history of each tx topic", kDriver);
  s.rx_topic = declare<std::string>(
    "rx_topic", "topic of a board's frames, {device} is its name", kNames);
  s.tx_topic = declare<std::string>(
    "tx_topic", "topic of frames for a board, {device} is its name", kNames);
  set_boards_service_ = declare<std::string>(
    "set_boards_service", "service that stops and starts boards", kNames);
  diagnostics_topic_ = declare<std::string>("diagnostics_topic", "topic of diagnostics", kNames);
  bus_stats_topic_ = declare<std::string>(
    "bus_stats_topic", "topic of the counts and timings of the bus", kNames);
  dump_service_ = declare<std::string>(
    "dump_service", "service that returns the driver's state as text", kNames);
  s.event_queue = declare<int64_t>("event_queue", "one-off frames that may wait", kDriver);
  s.silent_after = declare<double>("silent_after", "s without a frame: silent", kDriver);
  s.diagnostics_rate = declare<double>("diagnostics_rate", "Hz", kDriver);
  s.diagnostics_depth = declare<int64_t>(
    "diagnostics_depth", "history of the diagnostics topic", kDriver);
  s.retry_pause = declare<double>(
    "retry_pause", "s before a frame is sent again into a full queue", kDriver);
  s.retry_for = declare<double>("retry_for", "s a frame is retried before it is given up", kDriver);
  s.report_every = declare<double>("report_every", "s between warnings about failures", kDriver);
  s.safe_retry_every = declare<double>(
    "safe_retry_every", "s before a safe frame that was not sent is tried again", kDriver);
  s.receive_wait = declare<double>("receive_wait", "s one read of the bus waits", kDriver);
  s.link_wait = declare<double>("link_wait", "s the receive thread waits for a bus", kDriver);
  s.send_tick_min = declare<double>("send_tick_min", "s, shortest send wait", kDriver);
  s.send_tick_max = declare<double>("send_tick_max", "s, longest send wait", kDriver);
  s.warn_period = declare<double>("warn_period", "s between repeats of a warning", kDriver);
  s.restart_delay = declare<double>(
    "restart_delay", "s a changed restart value waits for more changes", kDriver);
  s.stats_rate = declare<double>("stats_rate", "Hz of the bus_stats topic", kDriver);
  s.stats_depth = declare<int64_t>("stats_depth", "history of the bus_stats topic", kDriver);
  s.event_log_size = declare<int64_t>(
    "event_log_size", "events the dump service keeps", kDriver);
  s.trace_boards = declare_optional<std::vector<std::string>>(
    "trace.boards", "boards whose frames are logged, empty: none").value_or(s.trace_boards);
  s.trace_direction = declare<std::string>(
    "trace.direction", "frames logged: rx, tx or both", kDriver);
  s.trace_throttle = declare<double>(
    "trace.throttle", "s between two logged frames of a board, 0: every frame", kDriver);
}

void BusParameters::declare_devices()
{
  const auto devices = declare<std::vector<std::string>>("devices", "boards on the bus", kNodes);
  for (const auto & name : devices) {
    DeviceSpec device;
    device.name = name;
    const std::string key = "device." + name;
    device.node_id = declare<int64_t>(key + ".node_id", "board on the bus", kNodes);
    device.board_class = declare<std::string>(key + ".class", "one of classes", kNodes);
    device.tx_depth = declare_optional<int64_t>(key + ".tx_depth", "history of its tx topic")
      .value_or(settings_.tx_depth);
    devices_.push_back(device);
  }
  const auto at_start = declare_optional<std::vector<std::string>>(
    "start_boards", "boards running from the start, the others are stopped, empty: all")
    .value_or(std::vector<std::string>());
  if (!at_start.empty()) {
    const std::set<std::string> wanted(at_start.begin(), at_start.end());
    unknown_at_start_ = unknown_boards(devices_, at_start);
    for (const DeviceSpec & device : devices_) {
      if (wanted.count(device.name) == 0) {
        stopped_at_start_.insert(device.name);
      }
    }
  }
}

void BusParameters::declare_classes()
{
  const auto classes = declare<std::vector<std::string>>("classes", "classes of boards", kNodes);
  for (const auto & name : classes) {
    ClassSpec board_class;
    board_class.name = name;
    const std::string key = "class." + name;
    const std::string file = class_file(name);
    const auto messages =
      declare_optional<std::vector<std::string>>(key + ".tx", "what may be sent")
      .value_or(std::vector<std::string>());
    for (const auto & message : messages) {
      MessageSpec spec;
      spec.name = message;
      const std::string prefix = key + "." + message;
      spec.type = declare<int64_t>(prefix + ".type", "message type", file);
      spec.kind = declare<std::string>(prefix + ".kind", "command, event or stop", file);
      spec.length = declare<int64_t>(prefix + ".length", "bytes", file);
      spec.safe = declare_optional<std::vector<int64_t>>(
        prefix + ".safe", "bytes sent on silence and exit").value_or(spec.safe);
      spec.at_start = declare_optional<bool>(
        prefix + ".at_start", "also before any command").value_or(spec.at_start);
      spec.cancels = declare_optional<std::vector<std::string>>(
        prefix + ".cancels", "safe frames this one stops").value_or(spec.cancels);
      board_class.tx.push_back(spec);
    }
    classes_.push_back(board_class);
  }
}

}  // namespace rover_can_bus
