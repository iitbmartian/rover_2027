// Health and traffic of the boards, judged from the frames seen on the bus. No ROS, time passed in.
//
// A board with a heartbeat is unhealthy only when that heartbeat is missing. A board without one is
// judged by its frames alone. Either is lost when nothing at all arrives, and becomes healthy again
// only after a few good ones in a row. Nothing here acts on the bus.
#pragma once

#include <array>
#include <cstdint>
#include <set>
#include <string>
#include <vector>

#include "rover_can/frame.hpp"

namespace rover_can
{

enum class Health {kUnknown, kHealthy, kUnhealthy, kLost, kStopped};

const char * health_name(Health health);

struct FrameType  // class.<class>.message.<name>
{
  std::string name;
  int64_t type = -1;
  int64_t length = -1;  // sent: exactly, received: at least
  bool sent = false;    // to the board
};

struct BoardSpec  // device.<name> and its class
{
  std::string name;
  int64_t node_id = -1;
  std::vector<FrameType> types;
  std::string heartbeat;          // received message that is the heartbeat, empty: none
  std::string heartbeat_request;  // sent message it answers with the sum of its bytes, empty: none
                                  // (the sum is cut to the reply's length, 1 or 2 bytes)
  double heartbeat_timeout = 0.5;  // s
  double silent_after = 1.0;       // s without any frame: lost
};

struct MonitorOptions
{
  int64_t id_shift = 5;
  int64_t bitrate = 500000;          // bit/s, for the load estimate
  double stuff_factor = 1.1;         // bit stuffing, on top of the nominal frame length
  int64_t good_before_healthy = 3;   // good heartbeats (or frames) in a row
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

struct BoardState
{
  BoardSpec spec;
  Health health = Health::kUnknown;
  std::string reason = "not heard yet";
  Tally rx;  // from the board
  Tally tx;  // to the board
  std::vector<TypeTally> types;
  uint64_t unknown_types = 0;
  uint64_t wrong_lengths = 0;
  uint64_t wrong_heartbeats = 0;
  double heartbeat_delay = -1.0;  // s, of the newest right reply

  // what the judgement rests on
  double since = 0.0;         // judging began: start of the monitor or the board was let through
  double alive_since = -1.0;  // frames arrive without a long gap since, -1: none since `since`
  double last_good = -1.0;    // newest right heartbeat
  double last_request = -1.0;
  bool wrong = false;         // the newest heartbeat was not right
  bool stopped = false;
  int64_t streak = 0;         // good ones in a row
  struct Request
  {
    int64_t sum = -1;
    int64_t stamp_ns = 0;
  };
  std::array<Request, 2> requests{};  // newest first: a reply may be late by one
};

struct BusCounts
{
  uint64_t frames = 0;
  uint64_t bytes = 0;
  uint64_t unknown_ids = 0;
  std::set<uint16_t> unknown_can_ids;  // at most kUnknownIdsKept
  double load = 0.0;                   // 0 to 1, in the last rate window
};

constexpr std::size_t kUnknownIdsKept = 32;

struct HealthChange
{
  std::size_t board;
  Health from;
  Health to;
  std::string reason;
};

class BusMonitor
{
public:
  // Throws std::invalid_argument whose message starts with the parameter name.
  BusMonitor(const MonitorOptions & options, const std::vector<BoardSpec> & boards, double now);

  // A frame seen on the bus, in either direction. frame.stamp_ns is used for the heartbeat delay.
  void frame(const Frame & frame, double now);

  // Judges every board. Returns those whose health changed.
  std::vector<HealthChange> evaluate(double now);

  // A stopped board is not judged. Let through again it starts as unknown. Seen at evaluate().
  void set_stopped(std::size_t board, bool stopped);

  void roll(double now);  // ends a rate window
  void reset_counts();    // counters and gaps, not the health

  const std::vector<BoardState> & boards() const {return boards_;}
  const BusCounts & bus() const {return bus_;}
  // -1 if there is no board of that name
  int index_of(const std::string & name) const;

private:
  void received(
    BoardState & board, const Frame & frame, const FrameType & type, bool right_length,
    double now);
  void requested(BoardState & board, const Frame & frame);

  MonitorOptions options_;
  std::vector<BoardState> boards_;
  std::array<int, 256> by_node_{};
  BusCounts bus_;
  double window_start_;
  double window_bits_ = 0.0;
};

// One line per board for the status command. wanted empty: all.
std::string board_lines(
  const BusMonitor & monitor, const std::vector<std::string> & wanted, double now);

}  // namespace rover_can
