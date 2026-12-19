// FileReader: the machine's own text files.
#include "rover_can_bus/can_supervisor/collectors/machine_ports.hpp"

#include <fstream>
#include <sstream>
#include <string>

namespace rover_can_bus::supervisor
{

std::optional<std::string> FileReader::read(const std::string & path)
{
  std::ifstream file(path);
  if (!file) {
    return std::nullopt;
  }
  std::stringstream text;
  text << file.rdbuf();
  return text.str();
}

}  // namespace rover_can_bus::supervisor
