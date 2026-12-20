// The parameters of the bench node, read through rover_can_bus's ParameterReader. Needs rclcpp. A
// value that is not set throws std::invalid_argument naming it and the file of configs/.
#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_bench/commands/command_maker.hpp"
#include "rover_bench/forms/board_form.hpp"
#include "rover_can_bus/parameters/parameter_reader.hpp"

namespace rover_bench
{

// The topics of one board.
struct BoardTopics
{
  std::string command;  // to the command mux, hw/<board>/bench_command
  std::string source;   // who drives the board, from its mux
  std::string mux;      // the name of the node of that mux, <board>_command_mux
  std::string state;    // what the board reports
};

// Everything the bench node reads.
struct BenchSettings
{
  std::string run_action;
  std::string stop_all_service;
  std::string safety_brake_topic;
  double tick_period = 0.0;    // s between two commands of a run
  double restart_delay = 0.0;  // s from the first change of a restart parameter to the restart
  double mux_hold = 0.0;       // s a command mux holds a board; a run ends when its source lags more
  int zero_frames = 0;         // zeros after a run
  int64_t command_depth = 0;
  std::vector<BoardForm> forms;               // in the order of `boards`
  std::map<std::string, BoardTopics> topics;  // by board
  AxisNumbers axis;                           // read only when a board is an ODrive axis
};

// Example (inside the node's constructor):
//   const BenchParameters parameters(*this);
//   RunSchedule schedule(parameters.settings().forms, parameters.settings().zero_frames);
class BenchParameters
{
public:
  // Throws std::invalid_argument whose message starts with or names the parameter.
  explicit BenchParameters(rclcpp::Node & node);

  const BenchSettings & settings() const {return settings_;}

  // Every parameter name the node asked for, for the table of LiveParameters.
  const std::vector<std::string> & names() const {return reader_.names();}

private:
  std::string text(const std::string & name, const std::string & description);
  double number(const std::string & name, const std::string & description);
  void read_boards();
  void read_axis();

  rover_can_bus::ParameterReader reader_;
  BenchSettings settings_;
};

}  // namespace rover_bench
