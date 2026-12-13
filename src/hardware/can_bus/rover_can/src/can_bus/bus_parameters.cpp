#include "rover_can/can_bus/bus_parameters.hpp"

#include <random>
#include <stdexcept>

#include "rover_can/codec/codec.hpp"

namespace rover_can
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

rcl_interfaces::msg::ParameterDescriptor BusParameters::describe(const std::string & description)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.description = description;
  descriptor.read_only = true;
  return descriptor;
}

std::invalid_argument BusParameters::not_set(const std::string & name, const std::string & file)
{
  return std::invalid_argument(
    "parameter " + name + " is not set; it belongs in configs/can/" + file);
}

void BusParameters::keep_error(const std::string & name, const std::exception & error)
{
  const std::string what = name + ": " + error.what();
  RCLCPP_ERROR(node_.get_logger(), "bad parameter %s", what.c_str());
  if (parameter_error_.empty()) {
    parameter_error_ = what;
  }
}

BusParameters::BusParameters(rclcpp_lifecycle::LifecycleNode & node)
: node_(node)
{
  declare_settings();
  declare_devices();
  declare_classes();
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
  s.heartbeat_tick = declare<double>(
    "heartbeat_tick", "s between looks at the heartbeats that are due", kDriver);
  s.warn_period = declare<double>("warn_period", "s between repeats of a warning", kDriver);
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
    declare_heartbeat(key + ".heartbeat", name);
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

void BusParameters::declare_heartbeat(const std::string & key, const std::string & class_name)
{
  HeartbeatClass beat;
  const std::string file = class_file(class_name);
  const auto message = declare_optional<std::string>(
    key + ".message", "tx frame that is the heartbeat");
  if (!message || message->empty()) {
    return;
  }
  beat.message = *message;
  beat.period = declare<double>(key + ".period", "s between heartbeats", file);
  beat.value_max = declare<int64_t>(key + ".value_max", "the numbers are 0 to this", file);
  beat.first_offset = declare<int64_t>(key + ".first.offset", "byte of the first", file);
  beat.first_type = declare<std::string>(key + ".first.type", "its type", file);
  beat.second_offset = declare<int64_t>(key + ".second.offset", "byte of the second", file);
  beat.second_type = declare<std::string>(key + ".second.type", "its type", file);
  beat.while_type = declare<int64_t>(
    key + ".while_type", "rx type that has to be heard, -1: always", file);
  beat.while_timeout = declare<double>(key + ".while_timeout", "s that type may be silent", file);
  heartbeat_classes_[class_name] = beat;
}

Heartbeats BusParameters::build_heartbeats(const BusMap & map) const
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
    spec.node_id = static_cast<uint8_t>(map.node_ids()[i]);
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

}  // namespace rover_can
