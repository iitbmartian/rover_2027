// DoctorHints: the table of fixes, by finding.
#include "rover_can_bus/can_doctor/checks/doctor_hints.hpp"

#include <map>
#include <string>

namespace rover_can_bus::doctor
{

namespace
{

constexpr char kSetup[] = "sudo $(ros2 pkg prefix rover_can_bus)/lib/rover_can_bus/setup_can.sh";

std::map<std::string, std::string> written_hints()
{
  std::map<std::string, std::string> table;
  table["lost"] = "candump -td -ta <the interface of {bus}>: no frames mean wiring, board power, ";
  table["lost"] += "crystal or bit rate";
  table["unhealthy"] = "frames arrive but the heartbeat is wrong: check the board's firmware ";
  table["unhealthy"] += "and its heartbeat settings (docs/can/manager.md)";
  // the board answers; the node that commands it, and so beats it, is absent
  table["no heartbeat sender"] = "nothing beats this board: the node that commands it sends ";
  table["no heartbeat sender"] += "its heartbeat, so start the board nodes with ";
  table["no heartbeat sender"] += "ros2 launch rover_actuators actuators.launch.py";
  table["unknown"] = "wait a few seconds; a board stays unknown until it sends frames";
  table["bus off"] = "check the wiring and the 120 ohm terminations, then ";
  table["bus off"] += "rover can restart --bus {bus}";
  table["not connected"] = std::string("bring the interface up: ") + kSetup;
  table["no diagnostics"] = "the manager hears no diagnostics: ros2 node list | grep {manager}";
  table["manager silent"] = "is {manager} running? ros2 node list, or: ";
  table["manager silent"] += kStartCommand;
  table["driver stopped"] = "rover can start --bus {bus}";
  table["driver gone"] = "ros2 lifecycle get /{driver}: is the process running? Or: ";
  table["driver gone"] += kStartCommand;
  table["unknown ids"] = "candump the bus and compare the ids with node_id in ";
  table["unknown ids"] += "configs/can/boards.yaml";
  table["under-voltage"] = "check the supply: a dip resets boards; a stiffer supply, ";
  table["under-voltage"] += "a shorter cable";
  return table;
}

const std::map<std::string, std::string> & hints()
{
  static const std::map<std::string, std::string> table = written_hints();
  return table;
}

}  // namespace

std::string DoctorHints::of(const std::string & key, const std::string & fill)
{
  const auto found = hints().find(key);
  if (found == hints().end()) {
    return "";
  }
  std::string text = found->second;
  const std::size_t open = text.find('{');
  const std::size_t close = text.find('}', open);
  if (open != std::string::npos && close != std::string::npos) {
    text.replace(open, close - open + 1, fill);
  }
  return text;
}

}  // namespace rover_can_bus::doctor
