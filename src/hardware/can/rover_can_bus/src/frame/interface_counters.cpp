#include "rover_can_bus/frame/interface_counters.hpp"

#include <fstream>

namespace rover_can_bus
{

uint64_t adapter_lost(const std::string & channel)
{
  uint64_t total = 0;
  for (const char * name : {"rx_over_errors", "rx_dropped", "rx_fifo_errors"}) {
    std::ifstream file("/sys/class/net/" + channel + "/statistics/" + name);
    uint64_t value = 0;
    if (file >> value) {
      total += value;
    }
  }
  return total;
}

}  // namespace rover_can_bus
