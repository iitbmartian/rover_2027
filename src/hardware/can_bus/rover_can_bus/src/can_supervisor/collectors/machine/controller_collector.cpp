// ControllerCollector: the mcp251x interrupt count, its irq thread priority and its log lines.
#include "rover_can_bus/can_supervisor/collectors/machine/controller_collector.hpp"

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <string>
#include <utility>
#include <vector>

#include "rover_can_bus/can_supervisor/plain_text.hpp"

namespace rover_can_bus::supervisor
{

namespace
{

constexpr char kChip[] = "mcp251x";
constexpr char kInterrupts[] = "/proc/interrupts";
constexpr char kPermission[] = "dmesg needs permission: sudo sysctl kernel.dmesg_restrict=0";

bool is_number(const std::string & word)
{
  const auto digit = [](char c) {return std::isdigit(static_cast<unsigned char>(c)) != 0;};
  return !word.empty() && std::all_of(word.begin(), word.end(), digit);
}

// The interrupt counts of one /proc/interrupts line, summed over the CPUs.
int64_t summed(const std::string & line)
{
  const std::vector<std::string> parts = words(line);
  int64_t total = 0;
  for (std::size_t i = 1; i < parts.size() && is_number(parts[i]); ++i) {
    total += std::stoll(parts[i]);
  }
  return total;
}

}  // namespace

ControllerCollector::ControllerCollector(
  std::string interface, DiskFiles & files, CommandRunner & runner, ControllerOptions options)
: interface_(std::move(interface)), files_(files), runner_(runner), options_(options)
{
}

Report ControllerCollector::collect(double now, bool expecting_traffic)
{
  std::vector<Finding> problems;
  Values values = interrupts(now, expecting_traffic, problems);
  values.merge(priority(problems));
  if (options_.kernel_log) {
    values.set("ctrl_kernel_log", kernel_log());
  }
  return Report::of(problems, values);
}

Values ControllerCollector::interrupts(
  double now, bool expecting_traffic, std::vector<Finding> & problems)
{
  const std::optional<std::string> text = files_.read(kInterrupts);
  if (!text) {
    return {{"ctrl_interrupts", "n/a (no /proc/interrupts on this machine)"}};
  }
  bool seen = false;
  int64_t count = 0;
  for (const std::string & line : lines_of(*text)) {
    if (contains(line, kChip)) {
      seen = true;
      count += summed(line);
    }
  }
  if (!seen) {
    return {{"ctrl_interrupts", "n/a (no mcp251x line in /proc/interrupts: no MCP2515 here)"}};
  }
  Values values{{"ctrl_interrupts", std::to_string(count)}};
  if (count_ && now > count_time_) {
    const double rate = static_cast<double>(count - *count_) / (now - count_time_);
    values.set("ctrl_interrupt_rate", fixed(rate, 1));
  }
  if (!count_ || count != *count_) {
    moved_at_ = now;
  }
  count_ = count;
  count_time_ = now;
  const double flat = now - moved_at_;
  if (expecting_traffic && flat >= options_.flat_after) {
    std::string text_of_flat = "no mcp251x interrupt for " + fixed(flat, 0) + " s while boards ";
    text_of_flat += "are silent: check the wiring, the crystal and the interrupt pin";
    problems.push_back({Level::kWarn, text_of_flat});
  }
  return values;
}

Values ControllerCollector::priority(std::vector<Finding> & problems)
{
  const CommandResult result = runner_.run({"ps", "-eo", "pid,cls,rtprio,comm"}, options_.timeout);
  if (!result.ran()) {
    return {{"ctrl_irq_priority", "n/a (ps is not installed)"}};
  }
  std::vector<std::string> thread;
  for (const std::string & line : lines_of(result.output)) {
    if (thread.empty() && contains(line, "irq/") && contains(line, kChip)) {
      thread = words(line);
    }
  }
  if (result.code != 0 || thread.size() < 3) {
    return {{"ctrl_irq_priority", "n/a (no irq thread of the mcp251x)"}};
  }
  const std::string & found = thread[2];
  const std::string wanted = std::to_string(options_.irq_priority);
  if (options_.irq_priority != 0 && found != wanted) {
    std::string text = "irq thread priority is " + found + ", configs say " + wanted;
    problems.push_back({Level::kWarn, text + ": activate the driver, it sets it"});
  }
  return {{"ctrl_irq_priority", found}};
}

std::string ControllerCollector::kernel_log()
{
  const std::string since = "-" + fixed(options_.log_window, 0) + " seconds";
  const CommandResult result = runner_.run({"dmesg", "--since", since}, options_.timeout);
  if (!result.ran()) {
    return "n/a (dmesg is not available)";
  }
  if (result.code != 0) {
    const bool denied = contains(result.output, "not permitted");
    return "n/a (" + (denied ? std::string(kPermission) : trimmed(result.output)) + ")";
  }
  std::vector<std::string> found;
  for (const std::string & line : lines_of(result.output)) {
    if (contains(line, kChip) || contains(line, interface_)) {
      found.push_back(line);
    }
  }
  const std::size_t wanted = static_cast<std::size_t>(std::max<int64_t>(options_.log_lines, 0));
  if (wanted > 0 && found.size() > wanted) {
    found.erase(found.begin(), found.end() - static_cast<std::ptrdiff_t>(wanted));
  }
  return found.empty() ? "none" : join(found, " | ");
}

}  // namespace rover_can_bus::supervisor
