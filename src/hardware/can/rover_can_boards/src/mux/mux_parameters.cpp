#include "rover_can_boards/mux/mux_parameters.hpp"

#include <string>

namespace rover_can_boards
{

MuxParameters::MuxParameters(rclcpp::Node & node)
: reader_(node)
{
  const auto topic = [this](const std::string & name, const std::string & description) {
      return reader_.required<std::string>(name, description, "mux.yaml");
    };
  const auto seconds = [this](const std::string & name, const std::string & description) {
      return reader_.required<double>(name, description, "mux.yaml");
    };
  MuxSettings & s = settings_;
  s.board = reader_.required<std::string>("board", "the board behind the mux", "boards.yaml");
  s.controls_topic = topic("controls_topic", "commands of the controls");
  s.bench_topic = topic("bench_topic", "commands of the Bench");
  s.command_topic = reader_.required<std::string>(
    "command_topic", "the board node's command", "boards.yaml");
  s.safety_brake_topic = reader_.required<std::string>(
    "safety_brake_topic", "the rover's brake", "boards.yaml");
  s.source_topic = topic("source_topic", "who drives the board: brake, bench, controls or none");
  s.command_depth = reader_.required<int64_t>(
    "command_depth", "history of the command topics", "boards.yaml");
  s.bench_hold = seconds("bench_hold", "s a Bench command keeps the board");
  s.check_period = seconds("check_period", "s between two looks whether the Bench went quiet");
  s.restart_delay = seconds("restart_delay", "s before a changed restart parameter acts");
}

}  // namespace rover_can_boards
