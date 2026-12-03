// Which commands have gone silent. No ROS. Thread safe.
#pragma once

#include <map>
#include <mutex>
#include <vector>

#include "rover_can/frame.hpp"

namespace rover_can
{

struct SafeRule
{
  Frame safe;            // sent when the command of this id stops, e.g. zero PWM
  bool at_start = true;  // also sent before any command arrived; false: only after the id was used
};

class CommandWatchdog
{
public:
  CommandWatchdog(int64_t timeout_ns, std::vector<SafeRule> rules);

  void fed(uint16_t id, int64_t now_ns);  // a command of this id arrived

  // This id is not used any more: not used and not due until fed again. An at_start rule is still
  // in all_safe(), and reset() gives it back its normal behaviour.
  void forget(uint16_t id);

  // Safe frames to send now: for each silent id once, then again every timeout while it stays
  // silent.
  std::vector<Frame> due(int64_t now_ns);

  // Safe frames of every rule that is at_start or was used: for exit and after the bus was lost.
  std::vector<Frame> all_safe() const;

  void reset();  // forget all commands, after the bus was lost
  void reset_board(int board, int id_shift);  // the same for the ids of one board (id >> id_shift)

private:
  struct State
  {
    SafeRule rule;
    bool used = false;
    bool forgotten = false;
    int64_t next_ns = 0;  // when the safe frame is due
  };
  static void reset(State & state);
  int64_t timeout_ns_;
  mutable std::mutex mutex_;
  std::map<uint16_t, State> states_;
};

}  // namespace rover_can
