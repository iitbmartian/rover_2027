#include "rover_can_bus/can_bus/report/bus_verdict.hpp"

namespace rover_can_bus
{

BusVerdictResult BusVerdict::inactive(const std::string & error, bool configured)
{
  BusVerdictResult out;
  out.level = error.empty() ? BusLevel::kWarn : BusLevel::kError;
  out.message = !error.empty() ? error : configured ? "inactive" : "not configured";
  return out;
}

BusVerdictResult BusVerdict::running(const BusReading & r)
{
  const DriverStats & stats = r.stats;
  const DriverStats & previous = r.previous;
  BusVerdictResult out;
  // losing data: any of these grew since the last report
  const bool losing = stats.send_failed > previous.send_failed ||
    stats.events_refused > previous.events_refused ||
    stats.kernel_dropped > previous.kernel_dropped ||
    stats.callback_errors > previous.callback_errors || r.adapter_lost > r.previous_adapter_lost;

  if (!stats.connected || stats.bus_off) {
    out.level = BusLevel::kError;
    out.message = stats.bus_off ? "bus off" : "not connected";
  } else if (losing) {
    out.level = BusLevel::kWarn;
    out.message = "losing frames";
  } else if (stats.error_frames > previous.error_frames) {
    out.level = BusLevel::kWarn;
    out.message = "bus errors";
  } else if (r.refused > r.previous_refused) {
    out.level = BusLevel::kWarn;
    out.message = "refusing frames on the tx topics";
  } else if (!r.silent.empty()) {
    out.level = BusLevel::kWarn;
    out.message = "silent: " + r.silent;
  } else {
    out.level = BusLevel::kOk;
    out.message = "ok";
  }
  return out;
}

}  // namespace rover_can_bus
