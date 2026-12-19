// The timed runs of the boards on the Bench, and the zeros that follow each. No ROS, time passed in
// as seconds.
#pragma once

#include <map>
#include <string>
#include <vector>

#include "rover_bench/forms/board_form.hpp"

namespace rover_bench
{

// {box name: value}: what one board is sent, each value as typed.
using Values = std::map<std::string, double>;

// The runs of every board of the Bench.
//
//   RunSchedule runs({fr_form, shoulder_form}, 25);
//   runs.start("fr", {{"motor2", 0.2}}, 2.0, now);   // "": started; else the reason it is refused
//   runs.tick(now);       // {"fr": {{"motor1", 0.0}, {"motor2", 0.2}}}
//   runs.stop("fr");      // the next 25 ticks send zeros, then fr is left out: quiet
class RunSchedule
{
public:
  // zero_frames: ticks of zeros after a run, at least 1. Throws std::invalid_argument otherwise.
  RunSchedule(const std::vector<BoardForm> & forms, int zero_frames);

  // Run one board from `now` for `seconds`; a box left out is 0. Returns why it is refused, empty
  // when it started: an unknown board or box, a value beyond its box, every value 0, a time that
  // is not above 0 or longer than the max_seconds of a box that moves. A refused run leaves the
  // board as it was; a new run replaces the board's run or its zeros.
  std::string start(
    const std::string & board, const Values & values, double seconds, double now);

  // End a board's run now; zeros follow. Nothing for a quiet board.
  void stop(const std::string & board);

  // End every run now.
  void stop_all();

  // Other limits for the same boards. A run whose values they no longer allow ends, with zeros;
  // the others go on. Returns the boards whose run ended.
  std::vector<std::string> set_forms(const std::vector<BoardForm> & forms);

  // Another number of zero ticks, from the next stop on; throws as the constructor does.
  void set_zero_frames(int zero_frames);

  bool running(const std::string & board) const;

  // True when a board neither runs nor has zeros left to send.
  bool quiet(const std::string & board) const;

  // True when every board is quiet.
  bool quiet() const {return runs_.empty() && zeros_.empty();}

  // s left of a board's run at `now`, 0 when it does not run.
  double remaining(const std::string & board, double now) const;

  // {board: values} to send at `now`: each run until its time is up, then its zeros. A board with
  // nothing to send is left out.
  std::map<std::string, Values> tick(double now);

  // The form of `board`, nullptr for an unknown one.
  const BoardForm * form(const std::string & board) const;

private:
  struct Run
  {
    Values values;
    double ends_at;
  };

  static std::string refusal(const BoardForm & form, const Values & values, double seconds);
  static std::string value_refusal(const BoardForm & form, const Values & values);
  static std::string time_refusal(const BoardForm & form, const Values & values, double seconds);
  std::string board_names() const;

  std::map<std::string, BoardForm> forms_;
  int zero_frames_ = 1;
  std::map<std::string, Run> runs_;
  std::map<std::string, int> zeros_;  // board: zero ticks still to send
};

}  // namespace rover_bench
