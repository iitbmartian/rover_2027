// The parameters of a command mux, read through rover_can_bus's ParameterReader. Needs rclcpp. A
// value that is not set throws std::invalid_argument naming it and the file of configs/can.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_can_bus/parameters/parameter_reader.hpp"

namespace rover_can_boards
{

// Everything one mux reads.
struct MuxSettings
{
  std::string board;
  std::string controls_topic;
  std::string bench_topic;
  std::string command_topic;
  std::string safety_brake_topic;
  std::string source_topic;    // who drives the board: brake, bench, controls or none
  int64_t command_depth = 0;
  double bench_hold = 0.0;     // s a Bench command keeps the board after it arrived
  double check_period = 0.0;   // s between two looks whether the Bench went quiet
  double restart_delay = 0.0;  // s from the first change of a restart parameter to the restart
};

// Example (inside the node's constructor):
//   const MuxParameters parameters(*this);
//   CommandMux mux(parameters.settings().bench_hold);
class MuxParameters
{
public:
  // Throws std::invalid_argument whose message starts with the parameter name.
  explicit MuxParameters(rclcpp::Node & node);

  const MuxSettings & settings() const {return settings_;}

  // Every parameter name the node asked for, for the table of LiveParameters.
  const std::vector<std::string> & names() const {return reader_.names();}

private:
  rover_can_bus::ParameterReader reader_;
  MuxSettings settings_;
};

}  // namespace rover_can_boards
