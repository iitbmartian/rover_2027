#include "rover_can_bus/can_supervisor/links/watch_parameters.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace rover_can_bus::supervisor
{

namespace
{

// The files of configs/can that hold the parameters, named when one is not set.
constexpr char kBuses[] = "buses.yaml";
constexpr char kNames[] = "names.yaml";
constexpr char kBoards[] = "boards.yaml";

}  // namespace

WatchParameters::WatchParameters(ParameterReader & reader)
: reader_(reader)
{
}

BusWatches WatchParameters::read()
{
  const auto names = reader_.required<std::vector<std::string>>(
    "bus_names", "buses with boards, in the order of buses.yaml", kBuses);
  std::vector<BusWatch> watches;
  for (const std::string & bus : names) {
    watches.push_back(read_bus(bus));
  }
  return BusWatches(watches);
}

BusWatch WatchParameters::read_bus(const std::string & bus)
{
  const std::string key = "bus." + bus + ".";
  BusWatch watch;
  watch.bus = bus;
  watch.interface = reader_.required<std::string>(key + "interface", "CAN interface", kBuses);
  watch.driver = reader_.required<std::string>(key + "driver", "node name of the driver", kBuses);
  watch.manager = reader_.required<std::string>(
    key + "manager", "node name of the manager", kBuses);
  watch.bitrate = reader_.required<int64_t>(key + "bitrate", "bit/s", kBuses);
  watch.txqueuelen = reader_.required<int64_t>(key + "txqueuelen", "frames", kBuses);
  watch.restart_ms = reader_.required<int64_t>(key + "restart_ms", "ms", kBuses);
  watch.boards = reader_.required<std::vector<std::string>>(
    key + "boards", "boards of the bus, in the order of boards.yaml", kBoards);
  watch.health_topic = reader_.required<std::string>(
    key + "health_topic", "name of a topic or service", kNames);
  watch.get_state_service = reader_.required<std::string>(
    key + "get_state_service", "name of a topic or service", kNames);
  watch.change_state_service = reader_.required<std::string>(
    key + "change_state_service", "name of a topic or service", kNames);
  watch.control_service = reader_.required<std::string>(
    key + "control_service", "name of a topic or service", kNames);
  return watch;
}

}  // namespace rover_can_bus::supervisor
