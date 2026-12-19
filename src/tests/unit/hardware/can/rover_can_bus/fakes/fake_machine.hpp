// A fake machine for the collectors of the supervisor: command outputs and files as plain data.
#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

#include "nlohmann/json.hpp"
#include "rover_can_bus/can_supervisor/collectors/machine_ports.hpp"

namespace fakes
{

/// Answers run(argv) from a table {command text: result}. A command that is not in the table
/// is "not installed". `calls` lists the commands run.
class FakeRunner : public rover_can_bus::supervisor::CommandRunner
{
public:
  FakeRunner() = default;

  /// One command (its words joined by spaces) ends with `code` and prints `output`.
  FakeRunner & answer(const std::string & command, int code, const std::string & output)
  {
    rover_can_bus::supervisor::CommandResult result;
    result.code = code;
    result.output = output;
    answers[command] = result;
    return *this;
  }

  rover_can_bus::supervisor::CommandResult run(
    const std::vector<std::string> & argv, double /*timeout*/) override
  {
    std::string text;
    for (const std::string & word : argv) {
      text += (text.empty() ? "" : " ") + word;
    }
    calls.push_back(text);
    const auto found = answers.find(text);
    if (found == answers.end()) {
      rover_can_bus::supervisor::CommandResult missing;
      missing.outcome = rover_can_bus::supervisor::RunOutcome::kNotInstalled;
      return missing;
    }
    return found->second;
  }

  std::map<std::string, rover_can_bus::supervisor::CommandResult> answers;
  std::vector<std::string> calls;
};

/// Reads files from a map {path: text}; a path that is not in it cannot be read.
class FakeFiles : public rover_can_bus::supervisor::DiskFiles
{
public:
  std::optional<std::string> read(const std::string & path) override
  {
    const auto found = files.find(path);
    if (found == files.end()) {
      return std::nullopt;
    }
    return found->second;
  }

  std::map<std::string, std::string> files;
};

/// Counters of `ip -json -details -statistics link show can0`; the rest has fixed values.
struct IpOptions
{
  std::string state = "ERROR-ACTIVE";
  int bitrate = 500000;
  int restart_ms = 100;
  int txqlen = 4;
  std::vector<std::string> flags{"NOARP", "UP", "LOWER_UP"};
  int bus_error = 0;
  int error_warning = 0;
  int bus_off = 0;
};

/// What `ip -json -details -statistics link show can0` prints, with these values.
inline std::string ip_output(const IpOptions & given = IpOptions())
{
  using Json = nlohmann::ordered_json;
  const Json xstats{
    {"restarts", 0}, {"bus_error", given.bus_error}, {"arbitration_lost", 0},
    {"error_warning", given.error_warning}, {"error_passive", 0}, {"bus_off", given.bus_off}};
  const Json info_data{
    {"state", given.state}, {"berr_counter", {{"tx", 0}, {"rx", 0}}},
    {"restart_ms", given.restart_ms},
    {"bittiming", {{"bitrate", given.bitrate}, {"sample_point", "0.875"}}}};
  const Json link{
    {"ifname", "can0"}, {"flags", given.flags}, {"operstate", "UP"}, {"txqlen", given.txqlen},
    {"linkinfo", {{"info_kind", "can"}, {"info_data", info_data}, {"info_xstats", xstats}}},
    {"stats64", {{"rx", {{"packets", 125}, {"errors", 0}, {"dropped", 2}}},
        {"tx", {{"packets", 100}, {"errors", 0}, {"dropped", 0}}}}}};
  return Json::array({link}).dump();
}

}  // namespace fakes
