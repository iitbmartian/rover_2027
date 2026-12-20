#include "rover_can_bus/can_bus/topics/board_gate_service.hpp"

#include <utility>

#include "rover_can_bus/can_bus/threads/steady_time.hpp"

namespace rover_can_bus
{
namespace
{

std::string joined(const std::vector<std::string> & names)
{
  std::string out;
  for (const auto & name : names) {
    out += (out.empty() ? "" : ",") + name;
  }
  return out;
}

}  // namespace

std::string BoardGateService::stopped_list() const
{
  std::vector<std::string> names;
  for (const DeviceSpec & device : devices_) {
    if (stopped_.count(device.name) != 0) {
      names.push_back(device.name);
    }
  }
  return joined(names);
}

void BoardGateService::apply(Driver & driver, const BoardTopics & topics) const
{
  for (const auto & board : topics.boards()) {
    driver.set_board(board->node_id, stopped_.count(board->name) == 0);
  }
}

void BoardGateService::handle(
  const CanBoards::Request & request, CanBoards::Response & response, std::mutex & mutex,
  const std::unique_ptr<Driver> & driver, const std::unique_ptr<BoardTopics> & topics)
{
  const std::string unknown = unknown_boards(devices_, request.boards);
  if (!unknown.empty()) {
    response.success = false;
    response.message = "unknown board: " + unknown + ", nothing changed";
    return;
  }
  std::lock_guard<std::mutex> lock(mutex);
  const std::set<std::string> asked(request.boards.begin(), request.boards.end());
  for (const DeviceSpec & device : devices_) {
    if (!asked.empty() && asked.count(device.name) == 0) {
      continue;
    }
    const bool changed = request.enable ?
      stopped_.erase(device.name) > 0 : stopped_.insert(device.name).second;
    if (!changed) {
      continue;
    }
    RCLCPP_INFO(
      logger_, "board %s %s", device.name.c_str(), request.enable ? "started" : "stopped");
    if (!topics) {
      continue;
    }
    for (const auto & board : topics->boards()) {
      if (board->name == device.name) {
        if (request.enable) {
          board->last_ns = steady_ns();  // silent_after counts from now
        }
        if (driver) {
          driver->set_board(board->node_id, request.enable);
        }
      }
    }
  }
  const std::string stopped = stopped_list();
  response.success = true;
  response.message = stopped.empty() ? "all boards running" : "stopped: " + stopped;
}

}  // namespace rover_can_bus
