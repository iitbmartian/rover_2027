#include "rover_can_boards/board/command_priority.hpp"

#include <string>

namespace rover_can_boards
{

CommandPriority::Verdict CommandPriority::from_mobility() const
{
  return source_ == CommandSource::kBench ? Verdict::kDrop : Verdict::kPass;
}

CommandPriority::Verdict CommandPriority::from_bench(bool zero)
{
  if (source_ == CommandSource::kBenchLocked && !zero) {
    return Verdict::kRefuse;
  }
  source_ = CommandSource::kBench;
  return Verdict::kPass;
}

bool CommandPriority::release()
{
  const bool changed = source_ != CommandSource::kMobility;
  source_ = CommandSource::kMobility;
  return changed;
}

bool CommandPriority::bench_gone()
{
  return release();
}

bool CommandPriority::brake_engaged()
{
  if (source_ != CommandSource::kBench) {
    return false;
  }
  source_ = CommandSource::kBenchLocked;
  return true;
}

std::string CommandPriority::name(CommandSource source)
{
  switch (source) {
    case CommandSource::kBench:
      return "bench";
    case CommandSource::kBenchLocked:
      return "mobility, bench locked until a zero command";
    case CommandSource::kMobility:
    default:
      return "mobility";
  }
}

}  // namespace rover_can_boards
