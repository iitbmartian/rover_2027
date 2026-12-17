// CommandPlanner and combine: what a control request addresses, and the one answer it gets.
#pragma once

#include <string>
#include <utility>
#include <vector>

namespace rover_can_bus::supervisor
{

/// One call to the manager of a bus: its whole stack (no boards) or some boards.
struct Forward
{
  std::string bus;
  std::vector<std::string> boards;

  bool operator==(const Forward & other) const
  {
    return bus == other.bus && boards == other.boards;
  }
};

/// The calls a request needs, in bus order, or the reason it is refused. Made by CommandPlanner.
struct CommandPlan
{
  std::string action;
  std::vector<Forward> forwards;
  std::vector<std::string> whole;  ///< buses whose whole stack is addressed
  std::string error;               ///< empty when the request is valid
};

/// The answer of one manager.
struct BusAnswer
{
  std::string bus;
  bool success = false;
  std::string text;
};

/// The one answer to a request.
struct Answer
{
  bool success = false;
  std::string text;
};

/// Turns an action, boards and a bus into a CommandPlan.
/**
 * \code{.cpp}
 * const rover_can_bus::supervisor::CommandPlanner planner({{"can0", {"fr", "fl"}}, {"can1", {"wrist"}}});
 * const auto plan = planner.plan("stop", {"wrist"}, "");
 * EXPECT_EQ(plan.forwards.front().bus, "can1");
 * EXPECT_TRUE(plan.whole.empty());
 * \endcode
 */
class CommandPlanner
{
public:
  /// Each bus with the names of its boards, in bus order.
  using BusBoards = std::vector<std::pair<std::string, std::vector<std::string>>>;

  explicit CommandPlanner(BusBoards boards);

  /// The plan for `action` (start, stop, restart or status) on `boards` (none: the whole stack)
  /// of `bus` (empty: every bus).
  CommandPlan plan(
    const std::string & action, const std::vector<std::string> & boards,
    const std::string & bus) const;

private:
  std::string refusal(
    const std::string & action, const std::vector<std::string> & boards,
    const std::string & bus) const;
  bool has_bus(const std::string & bus) const;

  BusBoards boards_;
};

/// One answer from the answers of the managers: one "bus: text" line each, a success when every
/// call succeeded, a failure when there was nobody to ask.
Answer combine(const std::vector<BusAnswer> & results);

}  // namespace rover_can_bus::supervisor
