// BusChecks: the interface, driver, manager, bus state and controller lines of one bus.
#include "rover_can_bus/can_doctor/checks/bus_checks.hpp"

#include <string>
#include <vector>

#include "rover_can_bus/can_doctor/checks/doctor_hints.hpp"
#include "rover_can_bus/can_supervisor/plain_text.hpp"

namespace rover_can_bus::doctor
{

namespace
{

using supervisor::Row;
using supervisor::contains;
using supervisor::join;
using supervisor::split;
using supervisor::starts_with;
using supervisor::without_prefix;
using supervisor::without_suffix;

constexpr char kRunMark[] = ": run ";

}  // namespace

std::vector<Verdict> BusChecks::of(const std::string & bus, const Row & row, bool direct)
{
  std::vector<Verdict> found = interface(bus, row);
  std::vector<std::vector<Verdict>> parts;
  if (!direct) {
    parts.push_back(driver(bus, row));
    parts.push_back(manager(bus, row));
  }
  parts.push_back(bus_state(bus, row));
  parts.push_back(controller(bus, row));
  for (const std::vector<Verdict> & part : parts) {
    found.insert(found.end(), part.begin(), part.end());
  }
  return found;
}

std::vector<Verdict> BusChecks::interface(const std::string & bus, const Row & row)
{
  const supervisor::Values & values = row.values;
  if (const std::string * missing = values.find("iface")) {
    const std::string reason = without_suffix(without_prefix(*missing, "n/a ("), ")");
    return {{VerdictLevel::kWarn, bus + ": interface not checked: " + reason, ""}};
  }
  const std::string * state = values.find("iface_state");
  if (state == nullptr) {
    return {};
  }
  const std::string own = row.hardware_id + " ";
  std::vector<std::string> said;
  for (const std::string & part : split(row.message, "; ")) {
    if (starts_with(part, own)) {
      said.push_back(without_prefix(part, own));
    }
  }
  if (said.empty()) {
    const std::string bitrate = values.text("iface_bitrate", "None");
    return {{VerdictLevel::kPass, bus + ": interface " + *state + ", bitrate " + bitrate, ""}};
  }
  const VerdictLevel level = *state == "BUS-OFF" ? VerdictLevel::kFail : VerdictLevel::kWarn;
  const std::string text = join(said, "; ");
  const std::size_t mark = text.find(kRunMark);
  if (mark == std::string::npos) {
    return {{level, bus + ": interface " + text, DoctorHints::of("bus off", bus)}};
  }
  const std::string fix = "run " + text.substr(mark + std::string(kRunMark).size());
  return {{level, bus + ": interface " + text.substr(0, mark), fix}};
}

std::vector<Verdict> BusChecks::driver(const std::string & bus, const Row & row)
{
  const std::string state = row.values.text("driver");
  if (state == "active") {
    if (contains(row.message, "driver sends no diagnostics")) {
      const std::string node = row.values.text("manager_node", "<manager>");
      const std::string fix = DoctorHints::of("no diagnostics", node);
      return {{VerdictLevel::kFail, bus + ": driver active but sends no diagnostics", fix}};
    }
    return {{VerdictLevel::kPass, bus + ": driver active", ""}};
  }
  if (state == "inactive" || state == "unconfigured") {
    const std::string fix = DoctorHints::of("driver stopped", bus);
    return {{VerdictLevel::kWarn, bus + ": driver " + state, fix}};
  }
  if (state == "waiting") {
    return {{VerdictLevel::kWarn, bus + ": driver state not read yet", ""}};
  }
  const std::string text = state == "no answer" ? "not answering" : state;
  const std::string node = row.values.text("driver_node", "<driver>");
  const std::string fix = DoctorHints::of("driver gone", node);
  return {{VerdictLevel::kFail, bus + ": driver " + text, fix}};
}

std::vector<Verdict> BusChecks::manager(const std::string & bus, const Row & row)
{
  const std::string state = row.values.text("manager");
  if (state == "alive") {
    return {{VerdictLevel::kPass, bus + ": manager alive", ""}};
  }
  if (state == "off") {
    return {{VerdictLevel::kWarn, bus + ": no manager runs, boards are not judged", ""}};
  }
  if (state == "waiting") {
    return {{VerdictLevel::kWarn, bus + ": manager not heard yet", ""}};
  }
  const std::string node = row.values.text("manager_node", "<manager>");
  const std::string fix = DoctorHints::of("manager silent", node);
  return {{VerdictLevel::kFail, bus + ": manager silent", fix}};
}

std::vector<Verdict> BusChecks::bus_state(const std::string & bus, const Row & row)
{
  const std::string * state = row.values.find("bus_state");
  if (state == nullptr) {
    return {};
  }
  std::vector<Verdict> found;
  const std::string text = bus + ": bus " + *state;
  if (*state == "ok") {
    found.push_back({VerdictLevel::kPass, text, ""});
  } else if (*state == "bus off" || *state == "not connected") {
    found.push_back({VerdictLevel::kFail, text, DoctorHints::of(*state, bus)});
  } else {
    found.push_back({VerdictLevel::kWarn, text, DoctorHints::of("bus off", bus)});
  }
  const std::string unknown_ids = row.values.text("unknown_ids", "0");
  if (unknown_ids != "0") {
    const std::string what = ": unknown ids: " + unknown_ids + " frames of a node that is no board";
    found.push_back({VerdictLevel::kWarn, bus + what, DoctorHints::of("unknown ids")});
  } else {
    found.push_back({VerdictLevel::kPass, bus + ": no unknown ids", ""});
  }
  return found;
}

std::vector<Verdict> BusChecks::controller(const std::string & bus, const Row & row)
{
  std::vector<Verdict> found;
  for (const std::string & part : split(row.message, "; ")) {
    if (contains(part, "mcp251x") || contains(part, "irq thread")) {
      found.push_back({VerdictLevel::kWarn, bus + ": controller: " + part, ""});
    }
  }
  return found;
}

}  // namespace rover_can_bus::doctor
