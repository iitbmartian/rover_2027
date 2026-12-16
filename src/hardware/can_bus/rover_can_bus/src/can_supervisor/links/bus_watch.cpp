// BusWatches: the buses a comma list names.
#include "rover_can_bus/can_supervisor/links/bus_watch.hpp"

#include <algorithm>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rover_can_bus/can_supervisor/plain_text.hpp"

namespace rover_can_bus::supervisor
{

BusWatches::BusWatches(std::vector<BusWatch> buses)
: buses_(std::move(buses))
{
}

std::vector<BusWatch> BusWatches::of(const std::string & wanted) const
{
  std::set<std::string> names;
  for (const std::string & piece : split(wanted, ",")) {
    if (!trimmed(piece).empty()) {
      names.insert(trimmed(piece));
    }
  }
  std::vector<BusWatch> used;
  std::vector<std::string> used_names;
  for (const BusWatch & watch : buses_) {
    if (!watch.boards.empty()) {
      used.push_back(watch);
      used_names.push_back(watch.bus);
    }
  }
  std::vector<std::string> unknown;
  for (const std::string & name : names) {  // a set: sorted, as the message wants
    if (std::find(used_names.begin(), used_names.end(), name) == used_names.end()) {
      unknown.push_back(name);
    }
  }
  if (!unknown.empty()) {
    const std::string why = "no boards on bus " + join(unknown, ", ");
    throw std::invalid_argument("buses: " + why + ": buses are " + join(used_names, ", "));
  }
  std::vector<BusWatch> found;
  for (const BusWatch & watch : used) {
    if (names.empty() || names.count(watch.bus) > 0) {
      found.push_back(watch);
    }
  }
  return found;
}

}  // namespace rover_can_bus::supervisor
