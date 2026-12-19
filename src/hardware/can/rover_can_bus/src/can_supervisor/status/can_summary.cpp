// CanSummary: the rows of each bus, the system row and the overall row with its reason.
#include "rover_can_bus/can_supervisor/status/can_summary.hpp"

#include <string>
#include <utility>
#include <vector>

#include "rover_can_bus/can_supervisor/plain_text.hpp"

namespace rover_can_bus::supervisor
{

namespace
{

constexpr char kSupplyHint[] = "check the supply";
constexpr char kSystemHardware[] = "raspberry pi";

}  // namespace

CanSummary::CanSummary(std::string prefix)
: bus_rows_(std::move(prefix))
{
}

std::vector<Row> CanSummary::rows(
  const std::vector<BusReading> & buses, const std::optional<SystemReading> & system,
  const std::string & snapshot) const
{
  std::vector<Row> rows;
  std::vector<std::string> phrases;
  std::size_t boards = 0;
  for (const BusReading & bus : buses) {
    const Judged bus_row = bus_rows_.bus(bus);
    std::vector<std::string> group = bus_row.phrases;
    rows.push_back(bus_row.row);
    for (const Judged & board : bus_rows_.boards(bus)) {
      rows.push_back(board.row);
      group.insert(group.end(), board.phrases.begin(), board.phrases.end());
      ++boards;
    }
    if (!group.empty()) {
      phrases.push_back(bus.bus + ": " + join(group, "; "));
    }
  }
  const Judged system_judged = system_row(system);
  phrases.insert(phrases.end(), system_judged.phrases.begin(), system_judged.phrases.end());
  for (const std::string & dip : supply_dips(buses, system)) {
    phrases.push_back(dip);
  }
  rows.push_back(system_judged.row);
  rows.push_back(overall(rows, phrases, buses.size(), boards, snapshot));
  return rows;
}

Judged CanSummary::system_row(const std::optional<SystemReading> & system) const
{
  std::vector<Finding> findings;
  Values values;
  if (system) {
    for (const Report & report : system->reports) {
      if (report.level != Level::kOk) {
        findings.push_back({report.level, report.text});
      }
      values.merge(report.values);
    }
  }
  std::vector<std::string> phrases;
  for (const Finding & finding : findings) {
    phrases.push_back("system: " + finding.text);
  }
  const Report judged = Report::of(findings, values);
  const std::string message = judged.text.empty() ? "ok" : judged.text;
  return {bus_rows_.row("system", judged.level, message, values, kSystemHardware), phrases};
}

std::vector<std::string> CanSummary::supply_dips(
  const std::vector<BusReading> & buses, const std::optional<SystemReading> & system)
{
  // a board that restarted while the supply flagged an under-voltage: blame the supply
  std::vector<std::string> found;
  if (!system || !system->under_voltage) {
    return found;
  }
  for (const BusReading & bus : buses) {
    if (!bus.health) {
      continue;
    }
    for (const BoardReading & board : bus.health->boards) {
      if (board.restarts_recent > 0) {
        std::string text = "board " + board.name + " restarted ";
        text += std::to_string(board.restarts_recent) + " times with under-voltage flagged: ";
        found.push_back(text + kSupplyHint);
      }
    }
  }
  return found;
}

Row CanSummary::overall(
  const std::vector<Row> & rows, const std::vector<std::string> & phrases, std::size_t buses,
  std::size_t boards, const std::string & snapshot) const
{
  std::vector<Level> levels;
  for (const Row & row : rows) {
    levels.push_back(row.level);
  }
  Level level = worst(levels);
  std::string message;
  if (!phrases.empty()) {
    message = join(phrases, "; ");
    if (!snapshot.empty()) {
      message += "; snapshot " + snapshot;
    }
    for (const std::string & phrase : phrases) {
      level = contains(phrase, kSupplyHint) ? Level::kError : level;
    }
  } else {
    const std::string bus_word = buses == 1 ? " bus" : " buses";
    const std::string board_word = boards == 1 ? " board" : " boards";
    message = std::to_string(buses) + bus_word + " and " + std::to_string(boards) + board_word;
    message += " ok";
  }
  Values values{{"buses", std::to_string(buses)}, {"boards", std::to_string(boards)}};
  if (!snapshot.empty()) {
    values.set("snapshot", snapshot);
  }
  return bus_rows_.row("overall", level, message, values);
}

}  // namespace rover_can_bus::supervisor
