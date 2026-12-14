// BoardChecks and PowerChecks: the checklist lines of a board row and of the system row.
#include "rover_can_bus/can_doctor/checks/board_checks.hpp"

#include <string>
#include <vector>

#include "rover_can_bus/can_doctor/checks/doctor_hints.hpp"
#include "rover_can_bus/can_supervisor/plain_text.hpp"

namespace rover_can_bus::doctor
{

using supervisor::Level;
using supervisor::Row;

std::vector<Verdict> BoardChecks::of(const std::string & name, const Row & row)
{
  const std::string state = supervisor::before(supervisor::before(row.message, ":"), ";");
  const std::string title = "board " + name + ": ";
  if (state == "healthy" && row.level == Level::kOk) {
    return {{VerdictLevel::kPass, title + "healthy, " + row.values.text("rx_rate") + " Hz", ""}};
  }
  if (state == "stopped") {
    return {{VerdictLevel::kPass, title + "stopped on purpose", ""}};
  }
  if (state == "lost" || state == "unhealthy") {
    // the manager says so while the board's heartbeat request stays absent
    const bool unbeaten = supervisor::contains(row.message, "none is being sent to it");
    const std::string fix =
      DoctorHints::of(unbeaten ? "no heartbeat sender" : state, row.values.text("bus"));
    return {{VerdictLevel::kFail, title + row.message, fix}};
  }
  return {{VerdictLevel::kWarn, title + row.message, DoctorHints::of(state)}};
}

std::vector<Verdict> PowerChecks::of(const Row & row)
{
  const supervisor::Values & values = row.values;
  if (const std::string * missing = values.find("power")) {
    const std::string reason =
      supervisor::without_suffix(supervisor::without_prefix(*missing, "n/a ("), ")");
    return {{VerdictLevel::kWarn, "power not checked: " + reason, ""}};
  }
  if (values.text("power_under_voltage_now") == "true") {
    return {{VerdictLevel::kFail, "power: under-voltage now", DoctorHints::of("under-voltage")}};
  }
  if (values.text("power_under_voltage_since_boot") == "true") {
    return {{VerdictLevel::kWarn, "power: under-voltage since boot",
      DoctorHints::of("under-voltage")}};
  }
  if (row.level != Level::kOk) {
    return {{VerdictLevel::kWarn, "power: " + row.message, ""}};
  }
  if (values.has("power_throttled") || values.has("soc_temperature")) {
    const std::string temperature = values.text("soc_temperature");
    const std::string text =
      "power: supply ok" + (temperature.empty() ? "" : ", SoC " + temperature + " C");
    return {{VerdictLevel::kPass, text, ""}};
  }
  return {};
}

}  // namespace rover_can_bus::doctor
