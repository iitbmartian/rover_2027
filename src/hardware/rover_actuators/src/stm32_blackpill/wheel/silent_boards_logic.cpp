#include "rover_actuators/stm32_blackpill/wheel/silent_boards.hpp"

namespace rover_actuators
{

SilentBoards::SilentBoards(std::size_t boards, double timeout)
: silent_(boards, false), timeout_(timeout) {}

bool SilentBoards::held(std::size_t board, double now) const
{
  return silent_.at(board) && now - heard_ < timeout_;
}

}  // namespace rover_actuators
