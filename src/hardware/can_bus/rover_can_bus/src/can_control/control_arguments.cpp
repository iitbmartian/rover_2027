#include "rover_can_bus/can_control/control_arguments.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>
#include <vector>

namespace rover_can_bus
{

namespace
{

const char * const kActions[] = {"start", "stop", "restart", "status"};

bool is_action(const std::string & word)
{
  return std::find(std::begin(kActions), std::end(kActions), word) != std::end(kActions);
}

void add_boards(const std::string & word, std::vector<std::string> & boards)
{
  std::size_t from = 0;
  while (from <= word.size()) {
    const std::size_t comma = word.find(',', from);
    const std::string name = word.substr(from, comma == std::string::npos ? comma : comma - from);
    if (!name.empty()) {
      boards.push_back(name);
    }
    if (comma == std::string::npos) {
      break;
    }
    from = comma + 1;
  }
}

}  // namespace

std::string ControlArguments::usage()
{
  return "usage: can_control [-h] [--service SERVICE] {start,stop,restart,status} [boards ...]\n"
         "\n"
         "Ask can_manager to start, stop, restart or describe the CAN bus: rover can does this.\n"
         "\n"
         "positional arguments:\n"
         "  {start,stop,restart,status}\n"
         "  boards               none: the whole stack\n"
         "\n"
         "options:\n"
         "  -h, --help           show this help message and exit\n"
         "  --service SERVICE    default: the control service of the first bus in "
         "configs/can/names.yaml";
}

ControlArguments ControlArguments::parse(const std::vector<std::string> & words)
{
  ControlArguments found;
  bool have_action = false;
  const std::string option = "--service";
  for (std::size_t i = 0; i < words.size(); ++i) {
    const std::string & word = words[i];
    if (word == option) {
      if (i + 1 >= words.size()) {
        throw std::invalid_argument("argument --service: expected one argument");
      }
      found.service = words[++i];
    } else if (word.rfind(option + "=", 0) == 0) {
      found.service = word.substr(option.size() + 1);
    } else if (word.size() > 1 && word[0] == '-') {
      throw std::invalid_argument("unrecognized arguments: " + word);
    } else if (!have_action) {
      if (!is_action(word)) {
        throw std::invalid_argument(
          "argument action: invalid choice: '" + word +
          "' (choose from 'start', 'stop', 'restart', 'status')");
      }
      found.action = word;
      have_action = true;
    } else {
      add_boards(word, found.boards);
    }
  }
  if (!have_action) {
    throw std::invalid_argument("the following arguments are required: action");
  }
  return found;
}

}  // namespace rover_can_bus
