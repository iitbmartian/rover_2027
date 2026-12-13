// The specs, state and counts of the boards and the bus that BusMonitor keeps. No ROS, time passed
// in.
//
// A board with a heartbeat is unhealthy only when that heartbeat is missing. A board without one is
// judged by its frames alone. Either is lost when nothing at all arrives, and becomes healthy again
// only after a few good ones in a row.
#pragma once

#include <array>
#include <cstdint>
#include <set>
#include <string>
#include <vector>

#include "rover_can/can_manager/health/frame_tally.hpp"

namespace rover_can
{

enum class Health {kUnknown, kHealthy, kUnhealthy, kLost, kStopped};

const char * health_name(Health health);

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

}  // namespace rover_can
