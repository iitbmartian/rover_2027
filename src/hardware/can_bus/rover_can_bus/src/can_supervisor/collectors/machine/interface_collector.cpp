// InterfaceCollector: ip and tc for one interface, judged against configs/.
#include "rover_can_bus/can_supervisor/collectors/machine/interface_collector.hpp"

#include <exception>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "rover_can_bus/can_supervisor/collectors/machine/link_json.hpp"
#include "rover_can_bus/can_supervisor/plain_text.hpp"

namespace rover_can_bus::supervisor
{

namespace
{

// The level of each CAN state; any other state is a warning.
Level state_level(const std::string & state)
{
  static const std::map<std::string, Level> levels{
    {"ERROR-ACTIVE", Level::kOk},
    {"ERROR-WARNING", Level::kWarn},
    {"ERROR-PASSIVE", Level::kWarn},
    {"BUS-OFF", Level::kError},
    {"STOPPED", Level::kWarn},
  };
  const auto found = levels.find(state);
  return found != levels.end() ? found->second : Level::kWarn;
}

int64_t count_of(const std::string & text)
{
  try {
    return std::stoll(text);
  } catch (const std::exception &) {
    return 0;
  }
}

}  // namespace

InterfaceCollector::InterfaceCollector(
  InterfaceExpectation expected, CommandRunner & runner, std::string setup_command,
  double timeout)
: expected_(std::move(expected)), runner_(runner), setup_(std::move(setup_command)),
  timeout_(timeout)
{
}

Report InterfaceCollector::collect()
{
  const std::string & name = expected_.interface;
  const std::vector<std::string> argv{
    "ip", "-json", "-details", "-statistics", "link", "show", name};
  const CommandResult result = runner_.run(argv, timeout_);
  if (!result.ran()) {
    return not_available("ip is not installed");
  }
  if (result.code != 0) {
    return not_available("interface " + name + " does not exist on this machine");
  }
  const std::optional<LinkFacts> facts = LinkJson::link(result.output);
  if (!facts) {
    return not_available("ip printed something this collector cannot read");
  }
  Values values = facts->values;
  if (const auto drops = qdisc_drops()) {
    values.set("iface_qdisc_drops", *drops);
  }
  return Report::of(problems(facts->up, values), values);
}

Report InterfaceCollector::not_available(const std::string & reason)
{
  return Report{Level::kOk, "", Values{{"iface", "n/a (" + reason + ")"}}};
}

std::optional<std::string> InterfaceCollector::qdisc_drops()
{
  const std::vector<std::string> argv{
    "tc", "-json", "-statistics", "qdisc", "show", "dev", expected_.interface};
  const CommandResult result = runner_.run(argv, timeout_);
  if (!result.ran() || result.code != 0) {
    return std::nullopt;
  }
  return LinkJson::first(result.output, "drops");
}

std::vector<Finding> InterfaceCollector::problems(bool up, const Values & values)
{
  const std::string & name = expected_.interface;
  const std::string fix = "run " + setup_;
  std::vector<Finding> found;
  if (!up) {
    found.push_back({Level::kWarn, name + " is down: " + fix});
  } else {
    const std::vector<std::pair<std::string, int64_t>> wanted{
      {"bitrate", expected_.bitrate},
      {"txqueuelen", expected_.txqueuelen},
      {"restart_ms", expected_.restart_ms},
    };
    std::vector<std::string> mismatches;
    for (const auto & [label, expected] : wanted) {
      const std::string * got = values.find("iface_" + label);
      if (got == nullptr || *got != std::to_string(expected)) {
        const std::string shown = got != nullptr ? *got : "unknown";
        mismatches.push_back(
          name + " " + label + " is " + shown + ", configs say " + std::to_string(expected));
      }
    }
    if (!mismatches.empty()) {
      found.push_back({Level::kWarn, join(mismatches, "; ") + ": " + fix});
    }
  }
  const std::string state = values.text("iface_state");
  const Level level = state_level(state);
  if (!state.empty() && level != Level::kOk) {
    found.push_back({level, name + " is " + state});
  }
  for (const Finding & rising : bus_off_rising(values)) {
    found.push_back(rising);
  }
  return found;
}

std::vector<Finding> InterfaceCollector::bus_off_rising(const Values & values)
{
  const int64_t count = count_of(values.text("iface_bus_off", "0"));
  const std::optional<int64_t> before = last_bus_off_;
  last_bus_off_ = count;
  if (!before || count <= *before) {
    return {};
  }
  const std::string times = std::to_string(count - *before);
  const std::string text = " went bus off " + times + " times since the last look";
  return {{Level::kWarn, expected_.interface + text}};
}

}  // namespace rover_can_bus::supervisor
