// Counting frames: totals, rates over a window and gaps, per board and per frame type. No ROS,
// time passed in.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace rover_can_bus
{

struct FrameType  // class.<class>.message.<name>
{
  std::string name;
  int64_t type = -1;
  int64_t length = -1;  // sent: exactly, received: at least
  bool sent = false;    // to the board
};

struct Tally
{
  uint64_t frames = 0;
  uint64_t bytes = 0;
  uint64_t recent_frames = 0;  // in the last complete rate window
  uint64_t recent_bytes = 0;
  double rate = 0.0;           // frames/s in that window
  double last = -1.0;          // time of the newest, -1: none
  double longest_gap = 0.0;    // s
  uint64_t window_frames = 0;  // totals when the window began
  uint64_t window_bytes = 0;
};

struct TypeTally
{
  FrameType type;
  Tally tally;
};

// The type a frame of a board belongs to.
struct TypeMatch
{
  TypeTally * found;
  bool unknown;  // not listed: it was added as "unknown"
};

// The counting rules, one function each.
//
// Example:
//   Tally tally;
//   FrameTally::add(tally, 8, 12.5);   // a frame of 8 bytes at t = 12.5 s
//   FrameTally::roll(tally, 1.0);      // a window of 1 s ended: tally.rate is frames/s
class FrameTally
{
public:
  // One frame of this many bytes at time now.
  static void add(Tally & tally, std::size_t bytes, double now);
  // A rate window of this many seconds ended.
  static void roll(Tally & tally, double elapsed);
  // Counters and gaps back to zero. The time of the newest frame stays, the health rests on it.
  static void reset(Tally & tally);

  // The direction comes from the type: on one machine the socket cannot tell the two apart. A type
  // listed both ways is sent when the length is the sent one. A type not listed is added as
  // "unknown", taken as the board's: the driver sends only what its table lists.
  static TypeMatch classify(std::vector<TypeTally> & types, int64_t number, int64_t length);
};

}  // namespace rover_can_bus
