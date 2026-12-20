#include "rover_can_bus/can_bus/threads/cpu_affinity.hpp"

#include <sched.h>
#include <unistd.h>

#include <set>
#include <stdexcept>

namespace rover_can_bus
{

int cpu_count()
{
  const long n = sysconf(_SC_NPROCESSORS_CONF);  // NOLINT(runtime/int)
  return n > 0 ? static_cast<int>(n) : 1;
}

std::vector<int> parse_cpu_list(
  const std::string & parameter, const std::vector<int64_t> & cpus, int count)
{
  std::vector<int> out;
  std::set<int64_t> seen;
  for (const int64_t cpu : cpus) {
    if (cpu < 0 || cpu >= count) {
      throw std::invalid_argument(
              parameter + ": cpu " + std::to_string(cpu) + " is not in 0 to " +
              std::to_string(count - 1) + " (this machine has " + std::to_string(count) + " cpus)");
    }
    if (!seen.insert(cpu).second) {
      throw std::invalid_argument(parameter + ": cpu " + std::to_string(cpu) + " is listed twice");
    }
    out.push_back(static_cast<int>(cpu));
  }
  return out;
}

bool set_thread_affinity(const std::vector<int> & cpus)
{
  if (cpus.empty()) {
    return true;
  }
  cpu_set_t set;
  CPU_ZERO(&set);
  for (const int cpu : cpus) {
    if (cpu < 0 || cpu >= CPU_SETSIZE) {
      return false;
    }
    CPU_SET(cpu, &set);
  }
  return sched_setaffinity(0, sizeof(set), &set) == 0;  // 0: the calling thread
}

std::vector<int> thread_affinity()
{
  std::vector<int> out;
  cpu_set_t set;
  CPU_ZERO(&set);
  if (sched_getaffinity(0, sizeof(set), &set) != 0) {
    return out;
  }
  for (int cpu = 0; cpu < CPU_SETSIZE; ++cpu) {
    if (CPU_ISSET(cpu, &set)) {
      out.push_back(cpu);
    }
  }
  return out;
}

std::string cpu_list_text(const std::vector<int> & cpus)
{
  std::string out;
  for (const int cpu : cpus) {
    out += (out.empty() ? "" : ",") + std::to_string(cpu);
  }
  return out;
}

}  // namespace rover_can_bus
