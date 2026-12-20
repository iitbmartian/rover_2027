#include "rover_can_bus/can_manager/control/board_names.hpp"

namespace rover_can_bus
{

std::set<std::string> split_names(const std::string & list)
{
  std::set<std::string> names;
  std::string name;
  for (const char c : list + ",") {
    if (c == ',') {
      if (!name.empty()) {
        names.insert(name);
      }
      name.clear();
    } else if (c != ' ') {
      name += c;
    }
  }
  return names;
}

std::string join_names(const std::vector<std::string> & names)
{
  std::string text;
  for (const auto & name : names) {
    text += (text.empty() ? "" : ",") + name;
  }
  return text;
}

}  // namespace rover_can_bus
