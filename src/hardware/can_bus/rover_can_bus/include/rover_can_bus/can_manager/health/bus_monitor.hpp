// Health and traffic of the boards, judged from the frames seen on the bus. No ROS, time passed in.
//
// A board with a heartbeat is unhealthy only when that heartbeat is missing. A board without one is
// judged by its frames alone. Either is lost when nothing at all arrives, and becomes healthy again
// only after a few good ones in a row. Nothing here acts on the bus.
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "rover_can_bus/can_manager/health/board_state.hpp"
#include "rover_can_bus/can_manager/health/bus_load.hpp"
#include "rover_can_bus/can_manager/health/frame_tally.hpp"
#include "rover_can_bus/can_manager/health/health_rules.hpp"
#include "rover_can_bus/frame/frame.hpp"

namespace rover_can_bus
{

// The judgement of every board. It keeps the state and calls FrameTally, HeartbeatCheck,
// HealthRules and BusLoad for the parts.
//
// Example:
//   BusMonitor monitor(MonitorOptions{}, {board_spec}, 0.0);
//   monitor.frame(frame, 0.01);        // every frame seen, either direction
//   for (const auto & change : monitor.evaluate(0.5)) {log(change.reason);}
//   monitor.roll(1.0);                 // every rate window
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

  // The good ones in a row that make a board healthy, from the next judgement on.
  void set_good_before_healthy(int64_t count) {rules_.set_good_before_healthy(count);}
  // The heartbeat_timeout and silent_after of each board, taken from the specs in the order of
  // the boards the monitor was made with.
  void set_timeouts(const std::vector<BoardSpec> & boards);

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

  MonitorOptions options_;
  std::vector<BoardState> boards_;
  std::array<int, 256> by_node_{};
  BusCounts bus_;
  HealthRules rules_;
  BusLoad load_;
};

}  // namespace rover_can_bus
