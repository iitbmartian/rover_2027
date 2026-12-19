// Which of two senders a board follows: mobility (or the arm) on hw/<board>/command, or the Bench
// on hw/<board>/bench_command. No ROS.
//
// A Bench command takes the board and holds it until the Bench releases it (Stop, STOP ALL), the
// Bench's publisher goes away, or the brake engages. While the Bench holds the board, mobility's
// commands are dropped. A Bench command passes even while the brake is engaged; a brake that
// engages while the Bench holds the board hands the board back and locks the Bench out until it
// sends a zero command, so a Bench that keeps sending cannot take the board again under the brake.
#pragma once

#include <string>

namespace rover_can_boards
{

enum class CommandSource
{
  kMobility,     // mobility or the arm drives the board
  kBench,        // the Bench holds the board
  kBenchLocked,  // the brake ended a Bench run; mobility drives, the Bench waits for a zero
};

// Example:
//   CommandPriority priority;
//   priority.from_bench(false);  // kPass: the Bench holds the board
//   priority.from_mobility();    // kDrop
//   priority.release();          // true: mobility again
class CommandPriority
{
public:
  enum class Verdict
  {
    kPass,    // encode and send it
    kDrop,    // ignore it: the other sender holds the board
    kRefuse,  // answer with the safe frames: the Bench is locked out
  };

  Verdict from_mobility() const;
  // zero: every value of the command is zero
  Verdict from_bench(bool zero);
  // Each returns true when the board changed hands.
  bool release();
  bool bench_gone();
  bool brake_engaged();

  CommandSource source() const {return source_;}
  bool bench_involved() const {return source_ != CommandSource::kMobility;}
  static std::string name(CommandSource source);

private:
  CommandSource source_ = CommandSource::kMobility;
};

}  // namespace rover_can_boards
