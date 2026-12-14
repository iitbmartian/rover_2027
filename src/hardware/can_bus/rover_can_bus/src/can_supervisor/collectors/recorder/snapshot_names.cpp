#include "rover_can_bus/can_supervisor/collectors/recorder/snapshot_names.hpp"

#include <cstdlib>
#include <ctime>
#include <string>

namespace rover_can_bus::supervisor
{

std::string SnapshotNames::folder(const std::string & path)
{
  const char * home = std::getenv("HOME");
  if (home == nullptr || path.empty() || path[0] != '~') {
    return path;
  }
  if (path.size() > 1 && path[1] != '/') {
    return path;
  }
  return std::string(home) + path.substr(1);
}

std::string SnapshotNames::stamp()
{
  const std::time_t now = std::time(nullptr);
  std::tm local{};
  localtime_r(&now, &local);
  char text[32];
  std::strftime(text, sizeof(text), "%Y-%m-%d_%H-%M-%S", &local);
  return text;
}

}  // namespace rover_can_bus::supervisor
