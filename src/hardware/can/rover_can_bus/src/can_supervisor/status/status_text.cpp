// StatusText: rows as lines, limited to boards or a bus.
#include "rover_can_bus/can_supervisor/status/status_text.hpp"

#include <set>
#include <string>
#include <vector>

#include "rover_can_bus/can_supervisor/plain_text.hpp"

namespace rover_can_bus::supervisor
{

std::vector<std::string> StatusText::lines(
  const std::vector<Row> & rows, const std::string & prefix, const std::set<std::string> & boards,
  const std::string & bus)
{
  std::vector<std::string> found;
  for (const Row & row : rows) {
    const std::string name = without_prefix(row.name, prefix + ": ");
    if (kept(name, row, boards, bus)) {
      std::string level = level_name(row.level);
      level.resize(6, ' ');
      found.push_back(level + " " + name + ": " + row.message);
    }
  }
  return found;
}

std::string StatusText::report(const std::vector<Row> & rows, const std::string & prefix)
{
  std::vector<std::string> out;
  for (const Row & row : rows) {
    const std::string name = without_prefix(row.name, prefix + ": ");
    out.push_back("[" + std::string(level_name(row.level)) + "] " + name + ": " + row.message);
    for (const Values::Item & item : row.values.items()) {
      out.push_back("    " + item.first + " = " + item.second);
    }
  }
  return join(out, "\n");
}

bool StatusText::kept(
  const std::string & name, const Row & row, const std::set<std::string> & boards,
  const std::string & bus)
{
  if (name == "overall" || (boards.empty() && bus.empty())) {
    return true;
  }
  if (starts_with(name, "board ")) {
    if (!boards.empty()) {
      return boards.count(without_prefix(name, "board ")) > 0;
    }
    const std::string * board_bus = row.values.find("bus");
    return board_bus != nullptr && *board_bus == bus;
  }
  if (starts_with(name, "bus ")) {
    return boards.empty() && (bus.empty() || without_prefix(name, "bus ") == bus);
  }
  return boards.empty() && bus.empty();
}

}  // namespace rover_can_bus::supervisor
