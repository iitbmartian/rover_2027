// The level and the message of the driver's diagnostics, decided from its counts. No ROS.
#pragma once

#include <cstdint>
#include <string>

#include "rover_can_bus/can_bus/driver/driver_stats.hpp"

namespace rover_can_bus
{

enum class BusLevel {kOk, kWarn, kError};

struct BusVerdictResult
{
  BusLevel level = BusLevel::kOk;
  std::string message;
};

// What one report is judged on: the counts now, and at the last report.
struct BusReading
{
  DriverStats stats;
  DriverStats previous;
  uint64_t adapter_lost = 0;
  uint64_t previous_adapter_lost = 0;
  uint64_t refused = 0;  // frames refused on the tx topics
  uint64_t previous_refused = 0;
  std::string silent;  // boards silent for too long, comma separated, empty: none
};

// The verdict of the driver, worst first: not connected or bus off, then losing data, bus errors,
// refused frames and silent boards.
//
// Example:
//   const BusVerdictResult verdict = BusVerdict::running(reading);
//   // verdict.level == BusLevel::kWarn, verdict.message == "losing frames"
class BusVerdict
{
public:
  // No driver: the node failed (error given), or is not active, or is not configured.
  static BusVerdictResult inactive(const std::string & error, bool configured);

  static BusVerdictResult running(const BusReading & reading);
};

}  // namespace rover_can_bus
