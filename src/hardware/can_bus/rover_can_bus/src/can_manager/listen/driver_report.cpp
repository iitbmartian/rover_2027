#include "rover_can_bus/can_manager/listen/driver_report.hpp"

#include <functional>

#include "rover_can_bus/can_manager/control/board_names.hpp"

namespace rover_can_bus
{
namespace
{

uint64_t to_count(const std::string & text)
{
  try {
    return std::stoull(text);
  } catch (const std::exception &) {
    return 0;
  }
}

}  // namespace

DriverView DriverReport::parse(const diagnostic_msgs::msg::DiagnosticStatus & status)
{
  DriverView view;
  view.status = status.message;
  std::map<std::string, std::string> values;
  for (const auto & item : status.values) {
    values[item.key] = item.value;
  }
  view.bus_off = values["link.bus_off"] == "true";
  view.kernel_dropped = to_count(values["link.kernel_dropped"]);
  view.replaced = to_count(values["tx.replaced"]);
  view.send_failed = to_count(values["tx.send_failed"]);
  view.refused = to_count(values["tx.refused"]);
  view.adapter_lost = to_count(values["link.adapter_lost"]);
  view.stack_stopped = values.count("link.connected") == 0 &&
    status.level != diagnostic_msgs::msg::DiagnosticStatus::ERROR;
  view.has_gate = values.count("stopped") != 0;
  if (view.has_gate) {
    view.stopped = split_names(values["stopped"]);
  }
  return view;
}

void DecoderNotes::note(
  const std::string & board, const std::string & name, const std::string & message, int level,
  double time)
{
  said_[board][name] = {message, level, time};
}

std::string DecoderNotes::text(const std::string & board, double time, double max_age) const
{
  const auto found = said_.find(board);
  if (found == said_.end()) {
    return "";
  }
  std::multimap<int, std::string, std::greater<int>> worst;  // equal levels stay in name order
  for (const auto & [name, said] : found->second) {
    if (time - said.time <= max_age) {
      worst.emplace(said.level, name + ": " + said.message);
    }
  }
  std::string out;
  for (const auto & [level, line] : worst) {
    out += (out.empty() ? "" : "; ") + line;
  }
  return out;
}

}  // namespace rover_can_bus
