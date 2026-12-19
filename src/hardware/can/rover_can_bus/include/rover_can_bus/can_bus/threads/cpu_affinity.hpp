// Pinning a thread to CPUs. No ROS. Linux only: elsewhere nothing can be set.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace rover_can_bus
{

// Number of CPUs of this machine.
int cpu_count();

// Checks the CPU list of a parameter and returns it as ints. Empty is allowed (no pinning).
// Throws std::invalid_argument whose message starts with the parameter name: a number below zero
// or not below cpu_count, or a number listed twice.
std::vector<int> parse_cpu_list(
  const std::string & parameter, const std::vector<int64_t> & cpus, int count = cpu_count());

// Pins the calling thread to these CPUs. False if not allowed or a CPU is not usable.
bool set_thread_affinity(const std::vector<int> & cpus);

// The CPUs the calling thread may run on, ascending.
std::vector<int> thread_affinity();

// "1,2", empty for none.
std::string cpu_list_text(const std::vector<int> & cpus);

}  // namespace rover_can_bus
