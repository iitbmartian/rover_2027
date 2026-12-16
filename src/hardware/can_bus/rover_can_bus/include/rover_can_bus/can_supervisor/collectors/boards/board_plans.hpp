// BoardPlans: the boards the board collector watches, each with its class and expected hash.
#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "rover_can_bus/can_supervisor/collectors/boards/board_layout.hpp"

namespace rover_can_bus::supervisor
{

/// One board to watch: its class and the config_hash its launch gives it. Made by BoardPlans.
struct BoardPlan
{
  std::string name;
  int64_t node_id = 0;
  BoardLayout layout;
  std::optional<int64_t> expected_hash;  ///< none where the launch gives the board none
};

/// One board of configs/can/boards.yaml.
struct BoardDevice
{
  std::string name;
  int64_t node_id = 0;
  std::string board_class;  ///< the name of its BoardLayout
};

/// The BoardPlan of every board, from the classes and the boards the node is given.
/**
 * \code{.cpp}
 * rover_can_bus::supervisor::BoardLayout wheel;
 * wheel.name = "wheel";
 * const rover_can_bus::supervisor::BoardPlans plans({wheel}, {{"fr", 1, "wheel"}, {"fl", 2, "wheel"}});
 * const auto chosen = plans.of({{"fr", 0x1234}}, std::set<std::string>{"fr"});
 * EXPECT_EQ(chosen.size(), 1u);
 * EXPECT_EQ(chosen.front().expected_hash, 0x1234);
 * \endcode
 */
class BoardPlans
{
public:
  /// \throws std::invalid_argument starting with "boards" for a board of a class not given.
  BoardPlans(std::vector<BoardLayout> classes, std::vector<BoardDevice> boards);

  /// Plans for `boards` (none: all), in board order; `hashes` holds the config_hash the launch
  /// gives each board.
  std::vector<BoardPlan> of(
    const std::map<std::string, int64_t> & hashes,
    const std::optional<std::set<std::string>> & boards = std::nullopt) const;

private:
  std::map<std::string, BoardLayout> classes_;
  std::vector<BoardDevice> boards_;
};

}  // namespace rover_can_bus::supervisor
