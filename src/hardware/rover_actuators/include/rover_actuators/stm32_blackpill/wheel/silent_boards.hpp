// Which boards of a node are sent no command because can_manager reports them not answering.
// No ROS.
#pragma once

#include <cstddef>
#include <vector>

namespace rover_actuators
{

// A report of can_manager says for each board it lists whether the board answers its heartbeat. A
// board that does not is held back until a report says it does again. A report older than the
// timeout counts for nothing: nothing is held then, so a stopped manager does not stop the wheels
// by itself. Times are seconds of a clock that never jumps.
//
// Example: four boards, one silent in a report at time 10:
//   SilentBoards silent(4, 2.0);
//   silent.heard(10.0);
//   silent.set(1, true);
//   silent.held(1, 11.0);  // true
//   silent.held(0, 11.0);  // false
//   silent.held(1, 12.5);  // false, the report is older than 2 s
class SilentBoards
{
public:
  SilentBoards(std::size_t boards, double timeout);

  // A report came at `now`.
  void heard(double now) {heard_ = now;}

  // The board at index `board` is silent in the newest report, or answers again.
  void set(std::size_t board, bool silent) {silent_.at(board) = silent;}

  // Whether no command is sent to the board at `now`.
  bool held(std::size_t board, double now) const;

private:
  std::vector<bool> silent_;
  double timeout_;
  double heard_ = -1e18;
};

}  // namespace rover_actuators
