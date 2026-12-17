// The specs, state and counts of the boards and the bus that BusMonitor keeps. No ROS, time passed
// in.
//
// A board is judged by its frames alone: lost when nothing arrives, healthy after a few frames in a
// row. Heartbeats are the board node's (rover_can_boards).
#pragma once

#include <cstdint>
#include <set>
#include <string>
#include <vector>

#include "rover_can_bus/can_manager/health/frame_tally.hpp"

namespace rover_can_bus
{

enum class Health {kUnknown, kHealthy, kLost = 3, kStopped};

const char * health_name(Health health);

struct BoardSpec  // device.<name> and its class
{
  std::string name;
  int64_t node_id{};
  std::vector<FrameType> types;
  double silent_after{};       // s without any frame: lost
};

struct MonitorOptions
{
  int64_t id_shift{};
  int64_t bitrate{};            // bit/s, for the load estimate
  double stuff_factor{};         // bit stuffing, on top of the nominal frame length
  int64_t good_before_healthy{};  // frames in a row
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

  // what the judgement rests on
  double since = 0.0;         // judging began: start of the monitor or the board was let through
  bool stopped = false;
  int64_t streak = 0;         // frames in a row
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

}  // namespace rover_can_bus
