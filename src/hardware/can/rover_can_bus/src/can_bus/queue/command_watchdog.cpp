#include "rover_can_bus/can_bus/queue/command_watchdog.hpp"

namespace rover_can_bus
{

CommandWatchdog::CommandWatchdog(int64_t timeout_ns, std::vector<SafeRule> rules)
: timeout_ns_(timeout_ns)
{
  for (const auto & rule : rules) {
    states_[rule.safe.id].rule = rule;
  }
}

void CommandWatchdog::fed(uint16_t id, int64_t now_ns)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto found = states_.find(id);
  if (found != states_.end()) {
    found->second.used = true;
    found->second.forgotten = false;
    found->second.next_ns = now_ns + timeout_ns_;
  }
}

void CommandWatchdog::forget(uint16_t id)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto found = states_.find(id);
  if (found != states_.end()) {
    found->second.used = false;
    found->second.forgotten = true;
  }
}

std::vector<Frame> CommandWatchdog::due(int64_t now_ns)
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<Frame> frames;
  for (auto & entry : states_) {
    State & state = entry.second;
    const bool watched = state.used || (state.rule.at_start && !state.forgotten);
    if (watched && now_ns >= state.next_ns) {
      frames.push_back(state.rule.safe);
      state.next_ns = now_ns + timeout_ns_;
    }
  }
  return frames;
}

std::vector<Frame> CommandWatchdog::all_safe() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<Frame> frames;
  for (const auto & entry : states_) {
    const State & state = entry.second;
    if (state.used || (state.rule.at_start && !state.forgotten)) {  // as in due()
      frames.push_back(entry.second.rule.safe);
    }
  }
  return frames;
}

void CommandWatchdog::reset()
{
  std::lock_guard<std::mutex> lock(mutex_);
  for (auto & entry : states_) {
    reset(entry.second);
  }
}

void CommandWatchdog::reset_board(int board, int id_shift)
{
  std::lock_guard<std::mutex> lock(mutex_);
  for (auto & entry : states_) {
    if (entry.first >> id_shift == board) {
      reset(entry.second);
    }
  }
}

void CommandWatchdog::reset(State & state)
{
  state.used = false;
  state.forgotten = false;
  state.next_ns = 0;
}

}  // namespace rover_can_bus
