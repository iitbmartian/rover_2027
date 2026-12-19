// Logs the frames of chosen boards, one line at most per board and direction in a time.
#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <map>
#include <mutex>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "rover_can_bus/frame/frame.hpp"

namespace rover_can_bus
{

enum class TraceDirection {kRx, kTx};

// The settings can change while the driver runs: set() may be called from any thread. A frame of a
// board that is not listed costs one atomic read when nothing is listed and one lookup otherwise.
// The sink is called outside the lock, with the finished line.
//
// Example:
//   FrameTrace trace([](TraceDirection direction, const std::string & line) {log(line);}, 5);
//   trace.set({"fr"}, "both", 0.5);
//   trace.rx("fr", frame, steady_ns());   // logs "fr rx type 3 length 8 data 01 02 ..."
//   trace.rx("fr", frame, steady_ns());   // inside the 0.5 s: logs nothing
//   trace.rx("fl", frame, steady_ns());   // not listed: logs nothing
class FrameTrace
{
public:
  using Sink = std::function<void(TraceDirection, const std::string &)>;

  // id_shift: bits of the message type in a frame id.
  FrameTrace(Sink sink, int id_shift)
  : sink_(std::move(sink)), id_shift_(id_shift) {}

  // The boards by name (empty names are ignored, an empty list traces nothing), the direction
  // (rx, tx or both) and the seconds between two lines of one board and direction.
  // Throws std::invalid_argument for a direction that is none of those.
  void set(const std::vector<std::string> & boards, const std::string & direction, double throttle);

  static bool valid_direction(const std::string & direction);

  void rx(const std::string & board, const Frame & frame, int64_t now_ns);
  void tx(const std::string & board, const Frame & frame, int64_t now_ns);

private:
  void log(
    TraceDirection direction, const std::string & board, const Frame & frame, int64_t now_ns);

  const Sink sink_;
  const int id_shift_;
  std::atomic<bool> active_{false};
  std::mutex mutex_;
  std::set<std::string> boards_;
  bool rx_ = false;
  bool tx_ = false;
  int64_t throttle_ns_ = 0;
  std::map<std::pair<std::string, int>, int64_t> last_ns_;  // board and direction
};

}  // namespace rover_can_bus
