// The live trace of one board node: which frames are logged, how often, and the text of a line. No
// ROS, time passed in.
#pragma once

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "rover_can_bus/codec/codec.hpp"

namespace rover_can_boards
{

enum class TraceSide {kRx, kTx};

// One value of a traced frame by its message field name, with the unit of the board.
struct TracedValue
{
  std::string name;
  double value = 0.0;
  std::string unit;
};

// One traced frame: its rule's name ("unlisted" for a frame no rule knows), the bytes and the
// values it carries by name.
struct TracedFrame
{
  std::string name;
  uint8_t type = 0;
  int length = 0;
  rover_can_bus::codec::Data data{};
  std::vector<TracedValue> values;
};

// `direction` is rx, tx, both or none; `throttle` is the seconds between two lines of one side
// (0: every frame). set() may be called at any time.
//
// Example:
//   BoardTrace trace("fr");
//   trace.set("both", 0.5);
//   if (trace.due(TraceSide::kRx, now_ns)) {
//     log(trace.line(TraceSide::kRx, frame));
//     // "fr rx motor_state type 4 length 8 data 01 02 ... | motor1.current 0.5 A"
//   }
class BoardTrace
{
public:
  explicit BoardTrace(std::string board)
  : board_(std::move(board)) {}

  // Throws std::invalid_argument for a direction that is none of the four and for a negative or
  // NaN throttle.
  void set(const std::string & direction, double throttle);

  static bool valid_direction(const std::string & direction);

  const std::string & direction() const {return direction_;}
  double throttle() const {return throttle_;}

  // True when this side is traced and the throttle has passed since its last line; then the time
  // is taken as the time of that line.
  bool due(TraceSide side, int64_t now_ns);

  std::string line(TraceSide side, const TracedFrame & frame) const;

private:
  std::string board_;
  std::string direction_ = "none";
  double throttle_ = 0.0;
  bool rx_ = false;
  bool tx_ = false;
  int64_t throttle_ns_ = 0;
  bool rx_logged_ = false;
  bool tx_logged_ = false;
  int64_t rx_last_ns_ = 0;
  int64_t tx_last_ns_ = 0;
};

}  // namespace rover_can_boards
