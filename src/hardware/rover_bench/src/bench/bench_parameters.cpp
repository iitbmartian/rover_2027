#include "rover_bench/bench/bench_parameters.hpp"

#include <algorithm>
#include <string>
#include <vector>

namespace rover_bench
{

namespace
{

constexpr const char * kFile = "bench/boards.yaml";
constexpr const char * kArmFile = "joints/arm/arm.yaml";

// FlatParameters over ROS parameters, each declared type-only and refused when not set.
class RosParameters : public FlatParameters
{
public:
  explicit RosParameters(rover_can_bus::ParameterReader & reader)
  : reader_(reader) {}

  std::string text(const std::string & name) override
  {
    return reader_.required<std::string>(name, "a value of a Bench form", kFile);
  }
  std::vector<std::string> texts(const std::string & name) override
  {
    return reader_.required<std::vector<std::string>>(name, "names of a Bench form", kFile);
  }

private:
  rover_can_bus::ParameterReader & reader_;
};

}  // namespace

BenchParameters::BenchParameters(rclcpp::Node & node)
: reader_(node)
{
  BenchSettings & s = settings_;
  s.run_action = text("run_action", "the action that runs one board");
  s.stop_all_service = text("stop_all_service", "the service that stops every run");
  s.safety_brake_topic = text("safety_brake_topic", "the rover's brake");
  s.tick_period = number("tick_period", "s between two commands of a run");
  s.restart_delay = number("restart_delay", "s before a changed restart parameter acts");
  s.mux_hold = number("mux_hold", "s a command mux holds a board after a command");
  s.zero_frames = static_cast<int>(
    reader_.required<int64_t>("zero_frames", "zeros after a run", kFile));
  s.command_depth = reader_.required<int64_t>(
    "command_depth", "history of the command topics", "boards.yaml");
  read_boards();
  read_axis();
}

std::string BenchParameters::text(const std::string & name, const std::string & description)
{
  return reader_.required<std::string>(name, description, kFile);
}

double BenchParameters::number(const std::string & name, const std::string & description)
{
  return reader_.required<double>(name, description, kFile);
}

void BenchParameters::read_boards()
{
  RosParameters flat(reader_);
  for (const std::string & board : flat.texts("boards")) {
    settings_.forms.push_back(BoardForm::from_parameters(board, flat));
    settings_.topics[board] = BoardTopics{
      text(board + ".command_topic", "where the runs of the board go"),
      text(board + ".source_topic", "who drives the board"),
      text(board + ".mux_node", "the node of the command mux of the board"),
      text(board + ".state_topic", "what the board reports")};
  }
}

void BenchParameters::read_axis()
{
  const auto & forms = settings_.forms;
  const bool any = std::any_of(
    forms.begin(), forms.end(),
    [](const BoardForm & form) {return form.message() == MessageKind::kOdrive;});
  if (!any) {
    return;
  }
  const auto cansimple = [this](const std::string & name) {
      return static_cast<int32_t>(
        reader_.required<int64_t>("odrive." + name, "CANSimple number", kArmFile));
    };
  const auto seconds = [this](const std::string & name, const std::string & description) {
      return reader_.required<double>("odrive." + name, description, kArmFile);
    };
  AxisNumbers & axis = settings_.axis;
  axis.closed_loop_state = cansimple("closed_loop_state");
  axis.velocity_mode = cansimple("velocity_mode");
  axis.passthrough_input = cansimple("passthrough_input");
  axis.mode_resend_period = seconds("mode_resend_period", "s between sending the modes again");
  axis.start_retry_period = seconds("start_retry_period", "s between asking for closed loop");
  axis.status_timeout = seconds("status_timeout", "s until an axis state is too old");
}

}  // namespace rover_bench
