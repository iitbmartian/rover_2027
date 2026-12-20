#include "rover_can_bus/can_supervisor/supervisor_parameters.hpp"

#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rover_can_bus/can_supervisor/links/watch_parameters.hpp"

namespace rover_can_bus::supervisor
{

namespace
{

// The files of configs/can that hold the parameters, named when one is not set.
constexpr char kSettings[] = "supervisor.yaml";
constexpr char kNames[] = "names.yaml";
constexpr char kBoards[] = "boards.yaml";
constexpr char kDriver[] = "driver.yaml";

}  // namespace

SupervisorParameters::SupervisorParameters(rclcpp::Node & node, bool with_boards)
: reader_(node), with_boards_(with_boards)
{
  read();
}

void SupervisorParameters::reload()
{
  const SupervisorSettings before = settings_;
  try {
    reader_.forget();
    settings_ = SupervisorSettings();
    read();
  } catch (...) {
    settings_ = before;
    throw;
  }
}

bool SupervisorParameters::update(const std::string & name, const rclcpp::ParameterValue & value)
{
  SupervisorSettings & s = settings_;
  const std::pair<const char *, double *> numbers[] = {
    {"period", &s.period}, {"status_rate", &s.status_rate},
    {"manager_timeout", &s.times.manager_timeout}, {"state_timeout", &s.times.state_timeout},
    {"confirm_timeout", &s.keeper.confirm_timeout}, {"command_timeout", &s.command_timeout},
    {"recover_after", &s.keeper.recover_after}, {"collect_period", &s.collect_period},
    {"command_limit", &s.collectors.command_limit}, {"flat_after", &s.collectors.flat_after},
    {"log_window", &s.collectors.log_window},
    {"temperature_warn", &s.collectors.temperature_warn},
    {"rate_window", &s.board_options.rate_window},
    {"rate_fraction", &s.board_options.rate_fraction},
    {"latency_warn", &s.board_options.latency_warn}, {"beat_timeout", &s.beat_timeout},
    {"restart_window", &s.board_options.restart_window},
    {"snapshot_window", &s.snapshot_window}, {"snapshot_holdoff", &s.snapshot_holdoff},
    {"snapshot_notice", &s.snapshot_notice}, {"doctor_wait", &s.doctor_wait},
    {"control_wait", &s.control_wait}, {"control_answer", &s.control_answer},
    {"restart_delay", &s.restart_delay}};
  for (const auto & number : numbers) {
    if (name == number.first) {
      *number.second = value.get<double>();
      return true;
    }
  }
  const std::pair<const char *, int64_t *> counts[] = {
    {"max_retries", &s.keeper.max_retries}, {"log_lines", &s.collectors.log_lines},
    {"snapshot_frames", &s.snapshot_frames}, {"snapshot_files", &s.snapshot_files}};
  for (const auto & count : counts) {
    if (name == count.first) {
      *count.second = value.get<int64_t>();
      return true;
    }
  }
  const std::pair<const char *, bool *> switches[] = {
    {"recover", &s.keeper.recover}, {"interface_check", &s.collectors.interface_check},
    {"controller_check", &s.collectors.controller_check},
    {"power_check", &s.collectors.power_check}, {"kernel_log", &s.collectors.kernel_log}};
  for (const auto & item : switches) {
    if (name == item.first) {
      *item.second = value.get<bool>();
      return true;
    }
  }
  if (name == "setup_command") {
    s.collectors.setup_command = value.get<std::string>();
    return true;
  }
  return false;
}

double SupervisorParameters::seconds(
  const std::string & name, const std::string & description, bool above_zero)
{
  const double value = reader_.required<double>(name, description, kSettings);
  if (!std::isfinite(value) || value < 0.0 || value > 1e9) {
    throw std::invalid_argument(name + ": must be a number from 0 to 1e9");
  }
  if (above_zero && !(value > 0.0)) {
    throw std::invalid_argument(name + ": must be above zero");
  }
  return value;
}

bool SupervisorParameters::flag(const std::string & name, const std::string & description)
{
  return reader_.required<bool>(name, description, kSettings);
}

int64_t SupervisorParameters::count(
  const std::string & name, const std::string & description, int64_t lowest)
{
  const int64_t value = reader_.required<int64_t>(name, description, kSettings);
  if (value < lowest) {
    throw std::invalid_argument(name + ": must be at least " + std::to_string(lowest));
  }
  return value;
}

std::string SupervisorParameters::text(const std::string & name, const std::string & file)
{
  const auto value = reader_.required<std::string>(name, "name of a topic or service", file);
  if (value.empty()) {
    throw std::invalid_argument(name + ": must not be empty");
  }
  return value;
}

void SupervisorParameters::read()
{
  SupervisorSettings & s = settings_;
  s.buses = reader_.required<std::string>(
    "buses", "comma list of the buses to watch, empty: every bus with boards", kSettings);
  s.times.manager_expected = flag("manager_expected", "false: no manager runs");
  s.restart_delay = seconds("restart_delay", "s a changed restart value waits", true);

  s.period = seconds("period", "s between two lifecycle polls", true);
  s.status_rate = seconds("status_rate", "Hz of can/status", true);
  s.times.manager_timeout = seconds("manager_timeout", "s without a CanHealth", true);
  s.times.state_timeout = seconds("state_timeout", "s without a GetState answer", true);
  s.keeper.confirm_timeout = seconds("confirm_timeout", "s to wait for the manager", false);
  s.command_timeout = seconds("command_timeout", "s one forwarded command may take", false);
  s.ask_limit = seconds("ask_limit", "s a GetState request stays open", true);
  s.change_limit = seconds("change_limit", "s a ChangeState request stays open", true);
  s.manager_wait = seconds("manager_wait", "s a command waits for the manager's service", true);
  s.keeper.recover = flag("recover", "bring back a driver that fell");
  s.keeper.recover_after = seconds("recover_after", "s a driver stays down before this", false);
  s.keeper.max_retries = count("max_retries", "failed steps in a row", 0);

  CollectorOptions & collectors = s.collectors;
  s.collect_period = seconds("collect_period", "s between readings of the machine", true);
  collectors.command_limit = seconds("command_limit", "s a program may run", true);
  collectors.interface_check = flag("interface_check", "ip: state, bitrate and error counts");
  collectors.controller_check = flag("controller_check", "MCP2515 interrupts, irq priority");
  collectors.power_check = flag("power_check", "vcgencmd get_throttled and temperature");
  collectors.setup_command = reader_.required<std::string>(
    "setup_command", "named in a mismatch", kSettings);
  collectors.flat_after = seconds("flat_after", "s without an interrupt", false);
  collectors.kernel_log = flag("kernel_log", "also show the CAN lines of dmesg");
  collectors.log_lines = count("log_lines", "newest CAN lines of the kernel log", 0);
  collectors.log_window = seconds("log_window", "s of kernel log to read", false);
  collectors.temperature_warn = seconds("temperature_warn", "degrees C of the SoC", false);
  collectors.irq_priority = reader_.required<int64_t>(
    "irq_priority", "SCHED_FIFO of the CAN interrupt thread, from the driver's file", kDriver);

  s.board_details = flag("board_details", "decode the boards' frames");
  s.beat_timeout = seconds("beat_timeout", "s a board node's report counts", true);
  s.frame_depth = count("frame_depth", "history of the frame subscriptions", 1);
  s.board_options.rate_window = seconds("rate_window", "s of a frame rate", true);
  s.board_options.rate_fraction = seconds("rate_fraction", "share of the period", false);
  s.board_options.latency_warn = seconds("latency_warn", "s from request to reply", false);
  s.board_options.restart_window = seconds("restart_window", "s a restart counts", false);

  s.recorder = flag("recorder", "write snapshots of the last frames");
  s.snapshot_frames = count("snapshot_frames", "frames kept per board", 1);
  s.snapshot_window = seconds("snapshot_window", "s of frames a snapshot holds", false);
  s.snapshot_files = count("snapshot_files", "newest snapshots kept", 1);
  s.snapshot_holdoff = seconds("snapshot_holdoff", "s between two snapshots", false);
  s.snapshot_notice = seconds("snapshot_notice", "s the status names a snapshot", false);
  s.log_dir = reader_.required<std::string>("log_dir", "where snapshots go", kSettings);

  s.doctor_wait = seconds("doctor_wait", "s the doctor waits for can/status", false);
  s.control_wait = seconds("control_wait", "s can_control waits for the service", false);
  s.control_answer = seconds("control_answer", "s can_control waits for the answer", false);

  s.status_topic = text("status_topic", kNames);
  s.control_service = text("control_service", kNames);
  s.snapshot_service = text("snapshot_service", kNames);
  s.rx_topic = text("rx_topic", kBoards);
  s.tx_topic = text("tx_topic", kBoards);
  s.health_topic = text("health_topic", kBoards);

  s.watches = WatchParameters(reader_).read().of(s.buses);
  if (with_boards_ && (s.board_details || s.recorder)) {
    s.board_data = BoardParameters(reader_).read();
  }
}

}  // namespace rover_can_bus::supervisor
