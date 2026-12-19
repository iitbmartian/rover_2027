// Who drives one board: the brake first, then a Bench command younger than the hold, then the
// controls. No ROS, time passed in as seconds.
#pragma once

#include <string>

namespace rover_can_boards
{

// Who drives the board now. kNone: no command heard yet, or only a Bench that went quiet.
enum class CommandSource { kNone, kControls, kBench, kBrake };

// "none", "controls", "bench" or "brake", as hw/<board>/command_source carries it.
std::string source_name(CommandSource source);

// What the mux does with a command it got.
enum class MuxAnswer
{
  kForward,  // send it on to the board
  kDrop,     // the controls while the Bench holds the board
  kStop,     // the brake is engaged, or a zero is awaited: send the stop instead (StopCommand)
};

// Picks the brake, the Bench or the controls for one board.
//
//   CommandMux mux(0.5);
//   mux.on_bench(now, false);          // kForward
//   mux.on_controls(now + 0.1, false); // kDrop: the Bench holds the board
//   mux.source(now + 0.5);             // kControls: the Bench went quiet, handed back
//   mux.on_brake(true);                // true: it engaged now, send the stop at once
//   mux.on_bench(now + 1.0, false);    // kStop: the brake is above the Bench too
class CommandMux
{
public:
  // hold: s a Bench command keeps the board after it arrived.
  explicit CommandMux(double hold);

  // Another hold, also for the Bench command that keeps the board now.
  void set_hold(double hold) {hold_ = hold;}

  // From now on every command is answered with the stop until a zero one arrives, as after a
  // restart of a board node: a change of a parameter never moves a board by itself.
  void wait_for_zero() {waiting_for_zero_ = true;}

  // The brake as heard; true: it engages with this call, so the stop is due now.
  bool on_brake(bool engaged);

  // A command at `now`; zero: it gives its board no motion.
  MuxAnswer on_controls(double now, bool zero);
  MuxAnswer on_bench(double now, bool zero);

  // Who drives the board at `now`.
  CommandSource source(double now) const;

private:
  bool bench_holds(double now) const;
  MuxAnswer pass(bool zero);

  double hold_;
  bool braked_ = false;
  bool waiting_for_zero_ = false;
  bool heard_controls_ = false;
  bool heard_bench_ = false;
  double last_bench_ = 0.0;
};

}  // namespace rover_can_boards
