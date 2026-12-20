// The text of the dump service: the settings, state, counts and recent events of a driver.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "rover_can_bus/can_bus/bus_settings.hpp"
#include "rover_can_bus/can_bus/driver/board_counters.hpp"
#include "rover_can_bus/can_bus/driver/driver_stats.hpp"
#include "rover_can_bus/can_bus/report/event_log.hpp"

namespace rover_can_bus
{

// A board of the driver as the dump shows it.
struct DumpBoard
{
  std::string name;
  uint8_t node_id = 0;
  bool stopped = false;
  BoardStats counts;
};

// What the dump is made of. stats holds the counts only while the driver runs (running).
struct DumpInput
{
  std::string node;      // name of the driver node
  std::string state;     // lifecycle state or why the driver does not run
  DriverSettings settings;
  bool running = false;
  DriverStats stats;
  std::vector<DumpBoard> boards;
  std::vector<LoggedEvent> events;  // oldest first
  int64_t now_ns = 0;               // steady clock, for the age of each event
};

// Example (inside the node's dump service):
//   response->message = DriverDump::render(input);
//   // "can_bus_can0: active\nsettings:\n  channel can0\n..."
class DriverDump
{
public:
  static std::string render(const DumpInput & input);
};

}  // namespace rover_can_bus
