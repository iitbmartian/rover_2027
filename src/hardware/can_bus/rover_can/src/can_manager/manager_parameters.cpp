#include "rover_can/can_manager/manager_parameters.hpp"

#include <cmath>
#include <map>
#include <stdexcept>

namespace rover_can
{

ManagerParameters::ManagerParameters(rclcpp::Node & node)
: node_(node)
{
  ManagerSettings & s = settings_;
  s.socket.channel = declare("channel", std::string("can0"), "CAN interface");
  s.socket.rx_buffer = static_cast<int>(
    declare("rx_buffer", int64_t{4194304}, "bytes of socket receive buffer"));
  MonitorOptions & options = s.monitor;
  options.id_shift = declare("id_shift", options.id_shift, "bus id = node << id_shift | type");
  options.bitrate = declare("bitrate", options.bitrate, "bit/s, for the load estimate");
  options.stuff_factor = declare("stuff_factor", options.stuff_factor, "added by bit stuffing");
  options.good_before_healthy = declare(
    "good_before_healthy", options.good_before_healthy, "good ones in a row before healthy");
  s.reconnect_period = positive_value(
    "reconnect_period", 0.5, "s between attempts to open the bus");
  s.poll_period = positive_value("poll_period", 0.005, "s between reads of the socket");
  s.publish_rate = positive_value("publish_rate", 2.0, "Hz of the health topic");
  s.rate_period = positive_value("rate_period", 1.0, "s of a rate window");
  s.driver_node = declare("driver_node", std::string("can_bus_can0"), "name of the driver");
  s.driver_timeout = positive_value("driver_timeout", 2.0, "s without diagnostics: driver gone");
  s.boards = declare_boards();

  ControlOptions & control = s.control;
  control.timeout = declare("control_timeout", control.timeout, "s for an answer");
  control.restart_pause = declare("restart_pause", control.restart_pause, "s inside a restart");
  control.reapply_period = declare(
    "reapply_period", control.reapply_period, "s between attempts to apply the boards again");
  s.get_state_service = name("get_state_service", "can_bus_can0/get_state");
  s.change_state_service = name("change_state_service", "can_bus_can0/change_state");
  s.set_boards_service = name("set_boards_service", "can_bus_can0/set_boards");

  s.log_dir = declare("log_dir", std::string("~/.ros/can_log"), "empty: no log file");
  s.log_max_bytes = declare("log_max_bytes", int64_t{5000000}, "size of one log file");
  s.log_files = declare("log_files", int64_t{5}, "log files kept");

  s.health_topic = name("health_topic", "can/can0/health");
  s.diagnostics_topic = name("diagnostics_topic", "diagnostics");
  s.control_service = name("control_service", "can/can0/control");
  s.reset_service = name("reset_service", "can/can0/health/reset");
}

double ManagerParameters::positive_value(
  const std::string & parameter, double fallback, const std::string & description)
{
  const double value = declare(parameter, fallback, description);
  if (!(std::isfinite(value) && value > 0.0 && value <= 1e6)) {
    throw std::invalid_argument(parameter + ": must be above zero (and at most 1e6)");
  }
  return value;
}

std::vector<BoardSpec> ManagerParameters::declare_boards()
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

}  // namespace rover_can
