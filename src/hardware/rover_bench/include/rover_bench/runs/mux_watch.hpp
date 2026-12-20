// Whether the command mux of a board still carries the Bench's run. No ROS, time passed in as seconds.
#pragma once

#include <map>
#include <string>

namespace rover_bench
{

// The mux of a board takes the Bench's command only while it is there to take it, and says so on
// hw/<board>/command_source. After the mux or the board node restarts, nothing says the run is
// still wanted, so a run ends as soon as its mux stops listening, or its source has not said "bench"
// for longer than one hold (bench_hold of configs/can/mux.yaml).
//
//   MuxWatch watch(0.5);
//   watch.begin("fr", now);                           // the run starts
//   watch.check("fr", true, "controls", now + 0.3);   // "": the mux has not had a hold yet
//   watch.check("fr", true, "bench", now + 0.6);      // "": it says bench
//   watch.check("fr", false, "bench", now + 0.7);     // "the command mux of fr stopped listening"
class MuxWatch
{
public:
  // hold: s a source may differ from "bench" while a run is active, above 0.
  explicit MuxWatch(double hold)
  : hold_(hold) {}

  // Another hold, from the next check on.
  void set_hold(double hold) {hold_ = hold;}

  // A run of `board` starts at `now`; the mux gets one hold to say "bench".
  void begin(const std::string & board, double now) {last_bench_[board] = now;}

  // The run of `board` is over.
  void end(const std::string & board) {last_bench_.erase(board);}

  // Empty while the run may go on, else why it ends. `listens`: the mux of the board subscribes to
  // the Bench's topic; `source`: the last text of hw/<board>/command_source, empty when never heard.
  // A board that has no begin gives empty.
  std::string check(
    const std::string & board, bool listens, const std::string & source, double now);

private:
  double hold_;
  std::map<std::string, double> last_bench_;  // board: when its source last said bench
};

}  // namespace rover_bench
