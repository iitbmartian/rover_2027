// SupervisorSettings and SupervisorParameters: every value of the supervisor, read from parameters.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "rclcpp/parameter_value.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_can_bus/can_supervisor/collectors/boards/board_detail.hpp"
#include "rover_can_bus/can_supervisor/collectors/boards/board_parameters.hpp"
#include "rover_can_bus/can_supervisor/collectors/collector_set.hpp"
#include "rover_can_bus/can_supervisor/control/driver_keeper.hpp"
#include "rover_can_bus/can_supervisor/control/supervisor_rules.hpp"
#include "rover_can_bus/can_supervisor/links/bus_watch.hpp"
#include "rover_can_bus/parameters/parameter_reader.hpp"

namespace rover_can_bus::supervisor
{

/// The values of the supervisor, every one read from the parameters.
struct SupervisorSettings
{
  std::string buses;  ///< comma list of the buses to watch, empty: every bus with boards
  std::vector<BusWatch> watches;  ///< the buses named by `buses`
  BoardData board_data;           ///< empty unless boards were read

  SupervisorTimes times;
  KeeperOptions keeper;
  double period = 0.0;           ///< s between two lifecycle polls
  double status_rate = 0.0;      ///< Hz of can/status
  double command_timeout = 0.0;  ///< s one forwarded command may take
  double ask_limit = 0.0;        ///< s a GetState request stays open
  double change_limit = 0.0;     ///< s a ChangeState request stays open
  double manager_wait = 0.0;     ///< s a command waits for the manager's service to appear
  double collect_period = 0.0;   ///< s between readings of the machine
  CollectorOptions collectors;

  bool board_details = false;
  double beat_timeout = 0.0;  ///< s a board node's report counts; older: the heartbeat is not ready
  int64_t frame_depth = 0;  ///< history of the subscriptions to the boards' frames
  BoardOptions board_options;

  bool recorder = false;
  int64_t snapshot_frames = 0;
  double snapshot_window = 0.0;
  int64_t snapshot_files = 0;
  double snapshot_holdoff = 0.0;
  double snapshot_notice = 0.0;
  std::string log_dir;

  double doctor_wait = 0.0;      ///< s the doctor waits for can/status
  double control_wait = 0.0;     ///< s can_control waits for the service
  double control_answer = 0.0;   ///< s can_control waits for the answer
  double restart_delay = 0.0;    ///< s a changed restart value waits for more changes

  std::string status_topic;
  std::string control_service;
  std::string snapshot_service;
  std::string rx_topic;  ///< pattern with {device}
  std::string tx_topic;
  std::string health_topic;  ///< pattern with {device}: the heartbeat of a board, from its node
};

/// Declares the parameters of the supervisor node and reads them into SupervisorSettings. Needs
/// rclcpp.
/**
 * A value that cannot be read throws std::invalid_argument whose message starts with its name. A
 * parameter that is not set throws one that names it and the file of configs/can that holds it.
 * The tools (can_doctor, can_control) read with `with_boards` false, which leaves the board
 * classes alone.
 *
 * \code{.cpp}
 * rclcpp::Node node("can_supervisor");
 * rover_can_bus::supervisor::SupervisorParameters parameters(node, true);  // throws: nothing is set
 * \endcode
 */
class SupervisorParameters
{
public:
  SupervisorParameters(rclcpp::Node & node, bool with_boards);

  const SupervisorSettings & settings() const {return settings_;}

  /// Every name declared so far, for the table of LiveParameters.
  const std::vector<std::string> & names() const {return reader_.names();}

  /// Takes a live value into the settings. False when the name is not a live one.
  bool update(const std::string & name, const rclcpp::ParameterValue & value);

  /// Reads every value again. Throws std::invalid_argument as the constructor does, and then the
  /// settings stay as they were.
  void reload();

private:
  void read();
  double seconds(const std::string & name, const std::string & description, bool above_zero);
  bool flag(const std::string & name, const std::string & description);
  int64_t count(const std::string & name, const std::string & description, int64_t lowest);
  std::string text(const std::string & name, const std::string & file);

  ParameterReader reader_;
  bool with_boards_;
  SupervisorSettings settings_;
};

}  // namespace rover_can_bus::supervisor
