// CanDoctor: sorts the rows of can/status into buses, boards and the machine, and checks each.
#include "rover_can_bus/can_doctor/can_doctor.hpp"

#include <string>
#include <utility>
#include <vector>

#include "rover_can_bus/can_doctor/checks/board_checks.hpp"
#include "rover_can_bus/can_doctor/checks/bus_checks.hpp"
#include "rover_can_bus/can_doctor/checks/doctor_hints.hpp"
#include "rover_can_bus/can_supervisor/plain_text.hpp"

namespace rover_can_bus::doctor
{

namespace
{

using supervisor::Row;

constexpr char kNotRunning[] =
  "can_supervisor is not running: the drivers, managers and boards were not checked";

/// A row and the part of its name after the kind: "bus can0" gives "can0".
using Named = std::pair<std::string, const Row *>;

}  // namespace

CanDoctor::CanDoctor(const std::string & prefix)
: prefix_(prefix + ": ")
{
}

std::vector<Verdict> CanDoctor::verdicts(const std::vector<Row> & rows, bool direct) const
{
  std::vector<Named> buses;
  std::vector<Named> boards;
  std::vector<Named> systems;
  for (const Row & row : rows) {
    const std::string name = supervisor::without_prefix(row.name, prefix_);
    const std::string kind = supervisor::before(name, " ");
    const Named named{supervisor::trimmed(supervisor::without_prefix(name, kind)), &row};
    if (kind == "bus") {
      buses.push_back(named);
    } else if (kind == "board") {
      boards.push_back(named);
    } else if (kind == "system") {
      systems.push_back(named);
    }
  }
  std::vector<Verdict> found;
  const auto add = [&found](const std::vector<Verdict> & more) {
      found.insert(found.end(), more.begin(), more.end());
    };
  for (const Named & bus : buses) {
    add(BusChecks::of(bus.first, *bus.second, direct));
  }
  if (direct) {
    found.push_back({VerdictLevel::kWarn, kNotRunning, kStartCommand});
  } else {
    for (const Named & board : boards) {
      add(BoardChecks::of(board.first, *board.second));
    }
  }
  for (const Named & system : systems) {
    add(PowerChecks::of(*system.second));
  }
  return found;
}

int CanDoctor::exit_code(const std::vector<Verdict> & verdicts)
{
  for (const Verdict & verdict : verdicts) {
    if (verdict.level == VerdictLevel::kFail) {
      return 1;
    }
  }
  return 0;
}

std::vector<std::string> CanDoctor::lines(const std::vector<Verdict> & verdicts)
{
  std::vector<std::string> out;
  for (const Verdict & verdict : verdicts) {
    std::string line = std::string(verdict_name(verdict.level)) + " " + verdict.text;
    if (!verdict.fix.empty()) {
      line += " -> " + verdict.fix;
    }
    out.push_back(line);
  }
  return out;
}

}  // namespace rover_can_bus::doctor
