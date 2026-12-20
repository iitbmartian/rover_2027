// BoardPlans: each board joined with its class and its expected config_hash.
#include "rover_can_bus/can_supervisor/collectors/boards/board_plans.hpp"

#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace rover_can_bus::supervisor
{

BoardPlans::BoardPlans(std::vector<BoardLayout> classes, std::vector<BoardDevice> boards)
: boards_(std::move(boards))
{
  for (BoardLayout & layout : classes) {
    const std::string name = layout.name;
    classes_[name] = std::move(layout);
  }
  for (const BoardDevice & board : boards_) {
    if (classes_.count(board.board_class) == 0) {
      const std::string what = board.name + " has the class " + board.board_class;
      throw std::invalid_argument("boards: " + what + ", which is not given");
    }
  }
}

std::vector<BoardPlan> BoardPlans::of(
  const std::map<std::string, int64_t> & hashes,
  const std::optional<std::set<std::string>> & boards) const
{
  std::vector<BoardPlan> plans;
  for (const BoardDevice & board : boards_) {
    if (boards && boards->count(board.name) == 0) {
      continue;
    }
    BoardPlan plan{board.name, board.node_id, classes_.at(board.board_class), std::nullopt};
    const auto hash = hashes.find(board.name);
    if (hash != hashes.end()) {
      plan.expected_hash = hash->second;
    }
    plans.push_back(plan);
  }
  return plans;
}

}  // namespace rover_can_bus::supervisor
