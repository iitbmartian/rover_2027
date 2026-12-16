// BoardCollector: what the frames of each board say, decoded with the layouts of its class.
#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "rover_can_bus/can_supervisor/collectors/boards/board_detail.hpp"
#include "rover_can_bus/can_supervisor/collectors/boards/board_plans.hpp"
#include "rover_can_bus/can_supervisor/collectors/boards/board_seen.hpp"
#include "rover_can_bus/can_supervisor/status/readings.hpp"

namespace rover_can_bus::supervisor
{

/// Decodes the frames of the planned boards and judges them.
/**
 * take() is called for every frame on can/<board>/rx and tx, detail() once per status cycle.
 * A frame of a board that is not planned, of a type its class does not list, or of another length
 * is ignored. Times are seconds of a steady clock.
 *
 * \code{.cpp}
 * using rover_can_bus::supervisor::FieldLayout;
 * rover_can_bus::supervisor::BoardLayout layout;
 * layout.name = "switch";
 * layout.frames.push_back({"limit", "rx", 10, 1, 0.0, {}});
 * layout.frames[0].fields.push_back(
 *   FieldLayout{"left", 0, rover_can_bus::codec::Type::kUint8, 1.0, "pressed", {}, {}});
 * rover_can_bus::supervisor::BoardCollector collector(
 *   {{"wrist", 5, layout, std::nullopt}}, {2.0, 0.5, 0.05, 30.0});
 * collector.take("wrist", "rx", 10, {1}, 0.0);
 * const auto report = collector.detail("wrist", "healthy", -1.0, 0.1);
 * EXPECT_EQ(report.values.text("limit.left"), "1 pressed (min 1, max 1)");
 * \endcode
 */
class BoardCollector
{
public:
  BoardCollector(const std::vector<BoardPlan> & plans, BoardOptions options);

  /// New settings, used from the next detail() on.
  void set_options(const BoardOptions & options);

  /// A frame of `direction` (rx or tx) and `frame_type` arrived at `now`.
  void take(
    const std::string & board, const std::string & direction, int64_t frame_type,
    const std::vector<uint8_t> & data, double now);

  /// How many restarts the board reported in the last restart_window seconds.
  int64_t restarts_recent(const std::string & board, double now);

  /// The report of one board: an ok report without values if never heard or not planned.
  /// `state` is its health state, `heartbeat_delay` in s (negative: not measured).
  Report detail(
    const std::string & board, const std::string & state, double heartbeat_delay, double now);

private:
  static const FrameLayout * layout_of(
    const BoardPlan & plan, const std::string & direction, int64_t frame_type);
  static void take_sent(
    BoardSeen & seen, const FrameLayout & layout, const std::vector<uint8_t> & data);
  static void take_values(BoardSeen & seen, const std::string & frame, const Decoded & values);
  static void take_reply(
    BoardSeen & seen, const BoardPlan & plan, const Decoded & values, double now);

  std::map<std::string, BoardPlan> plans_;
  std::map<std::string, BoardSeen> seen_;
  BoardOptions options_;
  BoardDetail detail_;
};

}  // namespace rover_can_bus::supervisor
