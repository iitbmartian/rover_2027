// FrameTopics: the rx and tx topic of every board the supervisor listens to.
#pragma once

#include <string>
#include <vector>

#include "rover_can_bus/can_supervisor/links/bus_watch.hpp"

namespace rover_can_bus::supervisor
{

/// One topic of a board's frames.
struct FrameTopic
{
  std::string topic;
  std::string board;
  std::string direction;  ///< rx or tx
};

/// The topics of the boards of `watches`, from the patterns of names.yaml. Holds no state.
/**
 * \code{.cpp}
 * rover_can_bus::supervisor::BusWatch can0;
 * can0.boards = {"fr"};
 * const auto topics = rover_can_bus::supervisor::FrameTopics::of({can0}, "can/{device}/rx", "can/{device}/tx");
 * EXPECT_EQ(topics.front().topic, "can/fr/rx");
 * EXPECT_EQ(topics.back().direction, "tx");
 * \endcode
 */
class FrameTopics
{
public:
  /// For each board in bus order: its rx topic, then its tx topic. `{device}` in a pattern is
  /// the board's name.
  static std::vector<FrameTopic> of(
    const std::vector<BusWatch> & watches, const std::string & rx_pattern,
    const std::string & tx_pattern);
};

}  // namespace rover_can_bus::supervisor
