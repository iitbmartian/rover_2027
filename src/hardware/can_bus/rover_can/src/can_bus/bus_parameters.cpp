#include "rover_can/can_bus/bus_parameters.hpp"

#include <random>
#include <stdexcept>

#include "rover_can/codec/codec.hpp"

namespace rover_can
{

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
}

void BusParameters::declare_devices()
{
  const std::vector<std::string> none;
  for (const auto & name : declare("devices", none, "boards on the bus")) {
    DeviceSpec device;
    device.name = name;
    const std::string key = "device." + name;
    device.node_id = declare(key + ".node_id", device.node_id, "board on the bus");
    device.board_class = declare(key + ".class", device.board_class, "one of classes");
    device.tx_depth = declare(key + ".tx_depth", settings_.tx_depth, "history of its tx topic");
    devices_.push_back(device);
  }
  const auto at_start = declare(
    "start_boards", none, "boards running from the start, the others are stopped, empty: all");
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
  const std::vector<std::string> none;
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

void BusParameters::declare_heartbeat(const std::string & key, const std::string & class_name)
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
