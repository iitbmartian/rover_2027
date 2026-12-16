// BusRows: the phrases of a driver, a manager and a board, and the rows they make.
#include "rover_can_bus/can_supervisor/status/bus_rows.hpp"

#include <algorithm>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "rover_can_bus/can_supervisor/plain_text.hpp"

namespace rover_can_bus::supervisor
{

namespace
{

const std::map<std::string, Finding> & driver_phrases()
{
  static const std::map<std::string, Finding> phrases{
    {"waiting", {Level::kWarn, "driver state not read yet"}},
    {"no answer", {Level::kError, "driver not answering"}},
    {"inactive", {Level::kWarn, "driver inactive"}},
    {"unconfigured", {Level::kWarn, "driver unconfigured"}},
  };
  return phrases;
}

const std::map<std::string, Finding> & manager_phrases()
{
  static const std::map<std::string, Finding> phrases{
    {"silent", {Level::kError, "manager silent"}},
    {"waiting", {Level::kWarn, "manager not heard yet"}},
    {"off", {Level::kWarn, "boards unknown, no manager"}},
  };
  return phrases;
}

// why a board is unknown, by the state of the manager
const std::map<std::string, std::string> & board_without_manager()
{
  static const std::map<std::string, std::string> why{
    {"silent", "manager silent"},
    {"waiting", "manager not heard yet"},
    {"off", "no manager"},
  };
  return why;
}

Level board_level(const std::string & state)
{
  if (state == "healthy" || state == "stopped") {  // stopped by command: nothing is wrong
    return Level::kOk;
  }
  return state == "unknown" ? Level::kWarn : Level::kError;  // unhealthy, lost
}

std::vector<std::string> texts_of(const std::vector<Finding> & findings)
{
  std::vector<std::string> texts;
  for (const Finding & finding : findings) {
    texts.push_back(finding.text);
  }
  return texts;
}

}  // namespace

BusRows::BusRows(std::string prefix)
: prefix_(std::move(prefix))
{
}

Row BusRows::row(
  const std::string & kind, Level level, const std::string & message, Values values,
  const std::string & hardware_id) const
{
  return Row{prefix_ + ": " + kind, level, message, std::move(values), hardware_id};
}

Judged BusRows::bus(const BusReading & bus) const
{
  std::vector<Finding> findings = driver(bus);
  for (const auto & part : {manager(bus), health(bus)}) {
    findings.insert(findings.end(), part.begin(), part.end());
  }
  for (const Report & report : bus.reports) {
    if (report.level != Level::kOk) {
      findings.push_back({report.level, report.text});
    }
  }
  Values values{{"driver", bus.driver_state}, {"manager", bus.manager}};
  if (!bus.driver_node.empty()) {
    values.set("driver_node", bus.driver_node);
  }
  if (!bus.manager_node.empty()) {
    values.set("manager_node", bus.manager_node);
  }
  if (!bus.note.empty()) {
    values.set("keeper", bus.note);
  }
  if (bus.health) {
    values.set("bus_state", bus.health->bus_state);
    values.set("load", fixed(bus.health->bus_load, 2));
    values.set("unknown_ids", std::to_string(bus.health->unknown_ids));
    values.set("error_frames", std::to_string(bus.health->error_frames));
  }
  for (const Report & report : bus.reports) {
    values.merge(report.values);
  }
  const Report judged = Report::of(findings, values);
  const std::string message = judged.text.empty() ? "ok" : judged.text;
  return {row("bus " + bus.bus, judged.level, message, values, bus.interface), texts_of(findings)};
}

std::vector<Finding> BusRows::driver(const BusReading & bus)
{
  const std::string & state = bus.driver_state;
  if (state == "active") {
    return {};
  }
  const auto known = driver_phrases().find(state);
  Finding found{Level::kError, "driver " + state};
  if (known != driver_phrases().end()) {
    found = known->second;
  }
  if (!bus.note.empty()) {
    found.text += " (" + bus.note + ")";
  }
  return {found};
}

std::vector<Finding> BusRows::manager(const BusReading & bus)
{
  const auto known = manager_phrases().find(bus.manager);
  if (known == manager_phrases().end()) {
    return {};
  }
  return {known->second};
}

std::vector<Finding> BusRows::health(const BusReading & bus)
{
  if (!bus.health) {
    return {};
  }
  const HealthReading & health = *bus.health;
  std::vector<Finding> found;
  if (!health.connected) {
    found.push_back({Level::kError, "not connected"});
  } else if (health.bus_state == "bus off") {
    found.push_back({Level::kError, "bus off"});
  } else if (health.bus_state != "ok") {
    found.push_back({Level::kWarn, "bus " + health.bus_state});
  }
  if (bus.driver_state == "active" && !health.driver_alive) {
    found.push_back({Level::kError, "driver sends no diagnostics"});
  }
  return found;
}

std::vector<Judged> BusRows::boards(const BusReading & bus) const
{
  std::vector<std::string> names = bus.boards;
  std::map<std::string, const BoardReading *> reported;
  if (bus.health) {
    for (const BoardReading & board : bus.health->boards) {
      reported[board.name] = &board;
      if (std::find(names.begin(), names.end(), board.name) == names.end()) {
        names.push_back(board.name);
      }
    }
  }
  std::vector<Judged> found;
  for (const std::string & name : names) {
    const auto known = reported.find(name);
    found.push_back(board(bus, name, known != reported.end() ? known->second : nullptr));
  }
  return found;
}

Judged BusRows::board(
  const BusReading & bus, const std::string & name, const BoardReading * reading) const
{
  const std::string kind = "board " + name;
  if (reading == nullptr) {
    const auto known = board_without_manager().find(bus.manager);
    const bool named = known != board_without_manager().end();
    const std::string why = named ? known->second : "not in the manager's report";
    std::vector<std::string> phrases;
    if (bus.health) {
      phrases.push_back("board " + name + " unknown");
    }
    return {row(kind, Level::kWarn, "unknown: " + why, Values{{"bus", bus.bus}}, name), phrases};
  }
  Level level = board_level(reading->state);
  std::string message = reading->state;
  if (!reading->reason.empty()) {
    message += ": " + reading->reason;
  }
  std::optional<std::string> phrase = board_phrase(*reading, level);
  if (reading->extra_level != Level::kOk) {
    level = worst({level, reading->extra_level});
    message += "; " + reading->extra_text;
    if (!phrase) {
      phrase = "board " + name + " " + reading->extra_text;
    }
  }
  Values values{
    {"bus", bus.bus},
    {"node_id", std::to_string(reading->node_id)},
    {"rx_rate", fixed(reading->rx_rate, 1)},
    {"last_age", fixed(reading->last_age, 3)},
    {"heartbeat_delay", fixed(reading->heartbeat_delay, 4)},
  };
  values.merge(reading->extra_values);
  if (reading->in_state >= 0) {
    values.set("in_state", fixed(reading->in_state, 1));
  }
  std::vector<std::string> phrases;
  if (phrase) {
    phrases.push_back(*phrase);
  }
  return {row(kind, level, message, values, name), phrases};
}

std::optional<std::string> BusRows::board_phrase(const BoardReading & reading, Level level)
{
  if (reading.state == "unknown") {
    return "board " + reading.name + " unknown";
  }
  if (level != Level::kError) {
    return std::nullopt;
  }
  std::string text = "board " + reading.name + " " + reading.state;
  if (reading.in_state >= 0) {
    text += " for " + fixed(reading.in_state, 0) + " s";
  }
  return text;
}

}  // namespace rover_can_bus::supervisor
