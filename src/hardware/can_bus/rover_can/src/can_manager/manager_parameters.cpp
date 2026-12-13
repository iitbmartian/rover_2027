#include "rover_can/can_manager/manager_parameters.hpp"

#include <cmath>
#include <map>
#include <stdexcept>
#include <utility>

#include "rover_can/can_manager/health/bus_monitor.hpp"

namespace rover_can
{
namespace
{

// The files of configs/can that hold the parameters, named when one is not set.
constexpr char kManager[] = "manager.yaml";
constexpr char kBuses[] = "buses.yaml";
constexpr char kNames[] = "names.yaml";
constexpr char kNodes[] = "nodes.yaml";

std::string class_file(const std::string & class_name)
{
  return "classes/" + class_name + ".yaml";
}

}  // namespace

std::invalid_argument ManagerParameters::not_set(
  const std::string & parameter, const std::string & file)
{
  return std::invalid_argument(
    "parameter " + parameter + " is not set; it belongs in configs/can/" + file);
}

ManagerParameters::ManagerParameters(rclcpp::Node & node)
: node_(node)
{
  read();
}

void ManagerParameters::reload()
{
  const ManagerSettings before = settings_;
  const auto own_timeout = own_heartbeat_timeout_;
  const auto own_silent = own_silent_after_;
  try {
    names_.clear();
    own_heartbeat_timeout_.clear();
    own_silent_after_.clear();
    settings_ = ManagerSettings();
    read();
    // what the monitor would refuse is refused here, while the old settings are still running
    static_cast<void>(BusMonitor(settings_.monitor, settings_.boards, 0.0));
  } catch (...) {
    settings_ = before;
    own_heartbeat_timeout_ = own_timeout;
    own_silent_after_ = own_silent;
    throw;
  }
}

bool ManagerParameters::update(const std::string & name, const rclcpp::ParameterValue & value)
{
  ManagerSettings & s = settings_;
  const std::pair<const char *, double *> numbers[] = {
    {"publish_rate", &s.publish_rate}, {"rate_period", &s.rate_period},
    {"poll_period", &s.poll_period}, {"driver_timeout", &s.driver_timeout},
    {"control_timeout", &s.control.timeout}, {"restart_pause", &s.control.restart_pause},
    {"reapply_period", &s.control.reapply_period}, {"log_warn_period", &s.log_warn_period},
    {"warn_period", &s.listen.warn_period}, {"restart_delay", &s.restart_delay}};
  for (const auto & number : numbers) {
    if (name == number.first) {
      *number.second = value.get<double>();
      return true;
    }
  }
  if (name == "good_before_healthy") {
    s.monitor.good_before_healthy = value.get<int64_t>();
  } else if (name == "log_max_bytes") {
    s.log_max_bytes = value.get<int64_t>();
  } else if (name == "log_files") {
    s.log_files = value.get<int64_t>();
  } else if (name == "heartbeat_timeout" || name == "silent_after") {
    const bool beat = name == "heartbeat_timeout";
    for (BoardSpec & board : s.boards) {
      const auto & own = beat ? own_heartbeat_timeout_ : own_silent_after_;
      if (own.count(board.name) == 0) {
        (beat ? board.heartbeat_timeout : board.silent_after) = value.get<double>();
      }
    }
  } else {
    return false;
  }
  return true;
}

void ManagerParameters::read()
{
  ManagerSettings & s = settings_;
  s.socket.channel = declare<std::string>("channel", "CAN interface", kBuses);
  s.socket.rx_buffer = static_cast<int>(
    declare<int64_t>("rx_buffer", "bytes of socket receive buffer", kManager));
  MonitorOptions & options = s.monitor;
  options.id_shift = declare<int64_t>("id_shift", "bus id = node << id_shift | type", kBuses);
  options.bitrate = declare<int64_t>("bitrate", "bit/s, for the load estimate", kBuses);
  options.stuff_factor = declare<double>("stuff_factor", "added by bit stuffing", kManager);
  options.good_before_healthy = declare<int64_t>(
    "good_before_healthy", "good ones in a row before healthy", kManager);
  s.reconnect_period = positive_value(
    "reconnect_period", "s between attempts to open the bus", kManager);
  s.poll_period = positive_value("poll_period", "s between reads of the socket", kManager);
  s.publish_rate = positive_value("publish_rate", "Hz of the health topic", kManager);
  s.rate_period = positive_value("rate_period", "s of a rate window", kManager);
  s.driver_node = declare<std::string>("driver_node", "name of the driver", kBuses);
  s.driver_timeout = positive_value(
    "driver_timeout", "s without diagnostics: driver gone", kManager);

  ListenOptions & listen = s.listen;
  listen.reconnect_period = s.reconnect_period;
  listen.read_batch = declare<int64_t>("read_batch", "most frames taken in one read", kManager);
  listen.batches_per_poll = declare<int64_t>(
    "batches_per_poll", "most reads in one poll", kManager);
  listen.oldest_frame = positive_value(
    "oldest_frame", "s a frame may have waited in the socket", kManager);
  listen.warn_period = positive_value(
    "warn_period", "s between two repeats of the warning about the bus", kManager);
  if (listen.read_batch < 1 || listen.batches_per_poll < 1) {
    throw std::invalid_argument("read_batch and batches_per_poll: must be at least 1");
  }

  s.boards = declare_boards();

  ControlOptions & control = s.control;
  control.timeout = declare<double>("control_timeout", "s for an answer", kManager);
  control.restart_pause = declare<double>("restart_pause", "s inside a restart", kManager);
  control.reapply_period = declare<double>(
    "reapply_period", "s between attempts to apply the boards again", kManager);
  s.get_state_service = declare<std::string>(
    "get_state_service", "name of a topic or service", kNames);
  s.change_state_service = declare<std::string>(
    "change_state_service", "name of a topic or service", kNames);
  s.set_boards_service = declare<std::string>(
    "set_boards_service", "name of a topic or service", kNames);

  s.log_dir = declare<std::string>("log_dir", "empty: no log file", kManager);
  s.log_max_bytes = declare<int64_t>("log_max_bytes", "size of one log file", kManager);
  s.log_files = declare<int64_t>("log_files", "log files kept", kManager);
  s.log_warn_period = positive_value(
    "log_warn_period", "s between two repeats of the warning about the log", kManager);

  s.health_depth = declare<int64_t>("health_depth", "history of the health topic", kManager);
  s.diagnostics_depth = declare<int64_t>(
    "diagnostics_depth", "history of the diagnostics published", kManager);
  s.listen_depth = declare<int64_t>(
    "listen_depth", "history of the diagnostics read", kManager);
  if (s.health_depth < 1 || s.diagnostics_depth < 1 || s.listen_depth < 1) {
    throw std::invalid_argument(
      "health_depth, diagnostics_depth and listen_depth: must be at least 1");
  }

  s.health_topic = declare<std::string>("health_topic", "name of a topic or service", kNames);
  s.diagnostics_topic = declare<std::string>(
    "diagnostics_topic", "name of a topic or service", kNames);
  s.control_service = declare<std::string>(
    "control_service", "name of a topic or service", kNames);
  s.reset_service = declare<std::string>("reset_service", "name of a topic or service", kNames);
  s.restart_delay = positive_value(
    "restart_delay", "s a changed restart value waits for more changes", kManager);
}

double ManagerParameters::positive_value(
  const std::string & parameter, const std::string & description, const std::string & file)
{
  const double value = declare<double>(parameter, description, file);
  if (!(std::isfinite(value) && value > 0.0 && value <= 1e6)) {
    throw std::invalid_argument(parameter + ": must be above zero (and at most 1e6)");
  }
  return value;
}

std::vector<BoardSpec> ManagerParameters::declare_boards()
{
  const std::vector<std::string> none;
  const double timeout = declare<double>(
    "heartbeat_timeout", "s without a heartbeat: unhealthy", kManager);
  const double silent = declare<double>("silent_after", "s without a frame: lost", kManager);

  std::map<std::string, BoardSpec> classes;
  const auto class_names =
    declare<std::vector<std::string>>("classes", "classes of boards", kNodes);
  for (const auto & board_class : class_names) {
    const std::string key = "class." + board_class;
    const std::string file = class_file(board_class);
    BoardSpec & spec = classes[board_class];
    for (const bool sent : {false, true}) {
      const std::string side = sent ? ".tx" : ".rx";
      const auto messages = declare_optional<std::vector<std::string>>(
        key + side, "messages of the class").value_or(none);
      for (const auto & message : messages) {
        FrameType type;
        type.name = message;
        type.sent = sent;
        const std::string prefix = key + ".message." + message;
        type.type = declare<int64_t>(prefix + ".type", "message type", file);
        type.length = declare<int64_t>(prefix + ".length", "bytes", file);
        spec.types.push_back(type);
      }
    }
    spec.heartbeat = declare_optional<std::string>(
      key + ".heartbeat", "received heartbeat").value_or(spec.heartbeat);
    spec.heartbeat_request = declare_optional<std::string>(
      key + ".heartbeat_request", "sent message the heartbeat answers")
      .value_or(spec.heartbeat_request);
  }

  std::vector<BoardSpec> boards;
  const auto devices = declare<std::vector<std::string>>("devices", "boards on the bus", kNodes);
  for (const auto & device : devices) {
    const std::string key = "device." + device;
    const auto board_class = declare<std::string>(key + ".class", "one of classes", kNodes);
    const auto found = classes.find(board_class);
    if (found == classes.end()) {
      throw std::invalid_argument(key + ".class: '" + board_class + "' is not in classes");
    }
    // the class gives the board its messages, the board may change any of them
    BoardSpec spec = found->second;
    for (auto & type : spec.types) {
      const std::string prefix = key + ".message." + type.name;
      type.type = declare_optional<int64_t>(prefix + ".type", "message type, this board")
        .value_or(type.type);
      type.length = declare_optional<int64_t>(prefix + ".length", "bytes, this board")
        .value_or(type.length);
    }
    spec.heartbeat = declare_optional<std::string>(
      key + ".heartbeat", "empty: none, this board").value_or(spec.heartbeat);
    spec.heartbeat_request = declare_optional<std::string>(
      key + ".heartbeat_request", "empty: none, this board").value_or(spec.heartbeat_request);
    spec.name = device;
    spec.node_id = declare<int64_t>(key + ".node_id", "board on the bus", kNodes);
    const auto own_timeout = declare_optional<double>(
      key + ".heartbeat_timeout", "s, this board");
    const auto own_silent = declare_optional<double>(key + ".silent_after", "s, this board");
    spec.heartbeat_timeout = own_timeout.value_or(timeout);
    spec.silent_after = own_silent.value_or(silent);
    if (own_timeout) {
      own_heartbeat_timeout_.insert(device);
    }
    if (own_silent) {
      own_silent_after_.insert(device);
    }
    boards.push_back(spec);
  }
  return boards;
}

}  // namespace rover_can
