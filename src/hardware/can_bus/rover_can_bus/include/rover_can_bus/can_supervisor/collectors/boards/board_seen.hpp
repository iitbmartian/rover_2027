// BoardSeen: what one board's frames showed so far, kept by the BoardCollector.
#pragma once

#include <deque>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "rover_can_bus/can_supervisor/collectors/boards/board_layout.hpp"

namespace rover_can_bus::supervisor
{

/// The lowest and highest value of one field since the start.
struct FieldRange
{
  std::string frame;
  std::string field;
  double low = 0.0;
  double high = 0.0;
};

/// What one board's frames showed so far. Plain state of the BoardCollector.
struct BoardSeen
{
  std::map<std::string, std::deque<double>> times;  ///< arrival times by frame name
  std::map<std::string, double> first;              ///< first arrival by frame name
  std::map<std::string, Decoded> last;              ///< newest values by frame name
  std::vector<FieldRange> ranges;                   ///< in the order the fields were first seen
  Decoded reply;                                    ///< the newest heartbeat reply, empty: none
  std::deque<double> restarts;                      ///< times a restart began
  bool restarted = false;
  std::optional<double> sent_sequence;              ///< of the newest sent frame with a sequence
};

}  // namespace rover_can_bus::supervisor
