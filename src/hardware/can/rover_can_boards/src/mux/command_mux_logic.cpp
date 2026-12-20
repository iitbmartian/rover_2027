#include "rover_can_boards/mux/command_mux.hpp"

#include <string>

namespace rover_can_boards
{

std::string source_name(CommandSource source)
{
  switch (source) {
    case CommandSource::kControls:
      return "controls";
    case CommandSource::kBench:
      return "bench";
    case CommandSource::kBrake:
      return "brake";
    case CommandSource::kNone:
      break;
  }
  return "none";
}

CommandMux::CommandMux(double hold)
: hold_(hold) {}

bool CommandMux::on_brake(bool engaged)
{
  const bool engages = engaged && !braked_;
  braked_ = engaged;
  return engages;
}

MuxAnswer CommandMux::on_controls(double now, bool zero)
{
  heard_controls_ = true;
  return !braked_ && bench_holds(now) ? MuxAnswer::kDrop : pass(zero);
}

MuxAnswer CommandMux::on_bench(double now, bool zero)
{
  heard_bench_ = true;
  last_bench_ = now;
  return pass(zero);
}

MuxAnswer CommandMux::pass(bool zero)
{
  if (braked_ || (waiting_for_zero_ && !zero)) {
    return MuxAnswer::kStop;
  }
  waiting_for_zero_ = false;
  return MuxAnswer::kForward;
}

CommandSource CommandMux::source(double now) const
{
  if (braked_) {
    return CommandSource::kBrake;
  }
  if (bench_holds(now)) {
    return CommandSource::kBench;
  }
  return heard_controls_ ? CommandSource::kControls : CommandSource::kNone;
}

bool CommandMux::bench_holds(double now) const
{
  return heard_bench_ && now - last_bench_ < hold_;
}

}  // namespace rover_can_boards
